/*
  spindle_servo.c - ClearPath-SD servo spindle on M-2 (lathe build)

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

// The spindle is a step and direction servo on M-2, driven by a velocity ramp in the sample
// interrupt: each sample the speed moves toward the target by the acceleration, and a fixed-point
// accumulator gives the whole steps for that sample. One multiply-free update per sample at any
// speed, instead of one event per step (compare grblHAL's stepper spindle plugin, which uses
// stepper2 and a timer interrupt per step).
//
// Settings: $458 steps per spindle revolution (motor steps/rev x gearing, may be fractional),
// $459 acceleration in rev/s^2. $30/$31 set the speed range, $340 the at-speed tolerance (M3/M4 wait
// for the speed when it is above 0) and the ccw bit of $16 inverts the direction.
// Speed changes, M5, reset and the E-stop all ramp at the same acceleration; with the E-stop the
// motor is disabled when the speed reaches zero (see driver.c).

#include "driver.h"

#if LATHE_SPINDLE

#include <math.h>
#include <string.h>

#include "grbl/nvs_buffer.h"

#include "clearcore_shim.h"
#include "spindle_servo.h"

#define FRAC_BITS        32
#define ONE              ((int64_t)1 << FRAC_BITS)
#define MAX_STEPS_SAMPLE (200000 / CC_SAMPLE_HZ) // The library's step rate limit per motor.

typedef struct {
    float steps_per_rev; // $458
    float accel;         // $459, rev/s^2
} servo_settings_t;

static servo_settings_t servo;
static nvs_address_t nvs_address = 0;
static spindle_id_t spindle_id = -1;
static spindle_state_t programmed = {0};
static float rpm_programmed = 0.0f;

// Speeds in steps per sample, Q32. Written by the foreground with interrupts off.
static volatile int64_t v_target = 0, v_now = 0, dv = 1;
static int64_t acc = 0;                  // Fractional steps, Q32. Sample interrupt only.
static volatile int64_t position = 0;    // Steps sent.
static volatile bool estop = false;
static float rpm_limit = 0.0f;           // From the step rate limit.

static float rpm_q = 0.0f;               // rpm to steps per sample, Q32. Single precision: also used in interrupts.

static int64_t rpm_to_q (float rpm)
{
    return (int64_t)(rpm * rpm_q);
}

static float q_to_rpm (int64_t q)
{
    return servo.steps_per_rev > 0.0f ? (float)((double)q / (double)ONE * (double)CC_SAMPLE_HZ * 60.0 / (double)servo.steps_per_rev) : 0.0f;
}

static void target_set (int64_t q)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    v_target = estop ? 0 : q;
    __set_PRIMASK(primask);
}

/* Sample interrupt */

int32_t spindle_servo_sample (bool motor_enabled)
{
    if(!motor_enabled) {
        v_now = 0;
        acc = 0;
        return 0;
    }

    int64_t v = v_now, t = estop ? 0 : v_target;

    if(v < t)
        v = (t - v) > dv ? v + dv : t;
    else if(v > t)
        v = (v - t) > dv ? v - dv : t;
    v_now = v;

    acc += v;
    int32_t n = (int32_t)(acc >> FRAC_BITS); // Arithmetic shift: rounds toward minus infinity.
    acc -= (int64_t)n << FRAC_BITS;
    position += n;

    return n;
}

void spindle_servo_estop (void)
{
    estop = true;
    v_target = 0;
}

void spindle_servo_estop_clear (void)
{
    estop = false;
}

bool spindle_servo_stopped (void)
{
    return v_now == 0;
}

uint32_t spindle_servo_stop_samples (void)
{
    int64_t max = rpm_to_q(rpm_limit);

    return (uint32_t)(max / (dv > 0 ? dv : 1)) + 1;
}

// Also called from the stepper interrupt: constant surface speed and overrides during motion.
static int64_t signed_target (float rpm)
{
    if(rpm > rpm_limit)
        rpm = rpm_limit;

    int64_t q = rpm_to_q(rpm);

    return (programmed.ccw ^ settings.pwm_spindle.invert.ccw) ? -q : q;
}

static void spindle_update_rpm (spindle_ptrs_t *spindle, float rpm)
{
    rpm_programmed = rpm;
    if(programmed.on)
        target_set(signed_target(rpm));
}

/* Foreground */

int64_t spindle_servo_position (void)
{
    int64_t p;

    do {
        p = position;
    } while(p != position);

    return p;
}

float spindle_servo_rpm (void)
{
    int64_t v;

    do {
        v = v_now;
    } while(v != v_now);

    return q_to_rpm(v);
}

float spindle_servo_target_rpm (void)
{
    int64_t v;

    do {
        v = v_target;
    } while(v != v_target);

    return q_to_rpm(v);
}

static void spindle_set_state_ (spindle_ptrs_t *spindle, spindle_state_t state, float rpm)
{
    programmed.on = state.on;
    programmed.ccw = state.ccw;
    rpm_programmed = rpm;

    if(state.on && rpm > 0.0f) {
        driver_spindle_motor_enable(true); // Kept enabled after a stop, like the axes with $1=255.
        target_set(signed_target(rpm));
    } else
        target_set(0); // Ramps down: M5, S0 and a reset.
}

static spindle_state_t spindle_get_state (spindle_ptrs_t *spindle)
{
    spindle_state_t state = {0};

    int64_t v, t;
    do {
        v = v_now;
        t = v_target;
    } while(v != v_now || t != v_target);

    state.on = programmed.on;
    state.ccw = programmed.ccw;
    // The core also waits for this after M5: stopped is "at speed" when off, so M5 returns once the
    // ramp down has finished.
    state.at_speed = v == t && (!programmed.on || cc_motor_enabled(SPINDLE_SERVO_MOTOR));

    return state;
}

static void limits_apply (spindle_ptrs_t *spindle)
{
    rpm_limit = servo.steps_per_rev > 0.0f ? (float)MAX_STEPS_SAMPLE * CC_SAMPLE_HZ * 60.0f / servo.steps_per_rev : 0.0f;

    spindle->rpm_min = settings.pwm_spindle.rpm_min;
    spindle->rpm_max = settings.pwm_spindle.rpm_max < rpm_limit ? settings.pwm_spindle.rpm_max : rpm_limit;
    spindle->at_speed_tolerance = settings.pwm_spindle.at_speed_tolerance;
    spindle->cap.rpm_range_locked = On;
}

static bool spindle_config (spindle_ptrs_t *spindle)
{
    if(spindle == NULL)
        return false;

    limits_apply(spindle);

    return servo.steps_per_rev > 0.0f;
}

void spindle_servo_settings_changed (void)
{
    // rev/s^2 to steps per sample per sample, Q32; at least one LSB so a ramp always ends.
    int64_t q = (int64_t)((double)servo.accel * (double)servo.steps_per_rev / ((double)CC_SAMPLE_HZ * CC_SAMPLE_HZ) * (double)ONE);
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    dv = q > 0 ? q : 1;
    rpm_q = (float)((double)servo.steps_per_rev / 60.0 / (double)CC_SAMPLE_HZ * (double)ONE);
    __set_PRIMASK(primask);

    spindle_ptrs_t *spindle;

    if(spindle_id >= 0) {
        if((spindle = spindle_get_hal(spindle_id, SpindleHAL_Configured)))
            limits_apply(spindle);
        if((spindle = spindle_get_hal(spindle_id, SpindleHAL_Active)))
            limits_apply(spindle);
    }
}

/* Settings: $458, $459 */

static const setting_detail_t servo_setting_details[] = {
    { Setting_UserDefined_8, Group_Spindle, "Spindle steps per revolution", "step/rev", Format_Decimal, "#####0.000", "1", "1000000", Setting_NonCore, &servo.steps_per_rev, NULL, NULL },
    { Setting_UserDefined_9, Group_Spindle, "Spindle acceleration", "rev/s^2", Format_Decimal, "###0.000", "0.1", "10000", Setting_NonCore, &servo.accel, NULL, NULL }
};

static const setting_descr_t servo_setting_descr[] = {
    { Setting_UserDefined_8, "Motor steps per spindle revolution: the servo's input resolution times the gear ratio, may be fractional." },
    { Setting_UserDefined_9, "Spindle acceleration and deceleration, also used for M5, reset and the E-stop ramp." }
};

static void servo_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&servo, sizeof(servo_settings_t), true);
}

static void servo_settings_restore (void)
{
    servo.steps_per_rev = 800.0f; // ClearPath default input resolution, direct drive.
    servo.accel = 20.0f;          // 1200 rpm/s.
    servo_settings_save();
}

static void servo_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&servo, nvs_address, sizeof(servo_settings_t), true) != NVS_TransferResult_OK ||
        !(servo.steps_per_rev > 0.0f) || !(servo.accel > 0.0f))
        servo_settings_restore();

    spindle_servo_settings_changed();
}

void spindle_servo_init (void)
{
    static setting_details_t setting_details = {
        .settings = servo_setting_details,
        .n_settings = sizeof(servo_setting_details) / sizeof(setting_detail_t),
        .descriptions = servo_setting_descr,
        .n_descriptions = sizeof(servo_setting_descr) / sizeof(setting_descr_t),
        .save = servo_settings_save,
        .load = servo_settings_load,
        .restore = servo_settings_restore
    };

    static const spindle_ptrs_t spindle = {
        .type = SpindleType_Stepper,
        .ref_id = SPINDLE_STEPPER,
        .config = spindle_config,
        .set_state = spindle_set_state_,
        .get_state = spindle_get_state,
        .update_rpm = spindle_update_rpm,
        .cap = { .variable = On, .direction = On, .at_speed = On, .rpm_range_locked = On, .gpio_controlled = On }
    };

    if((nvs_address = nvs_alloc(sizeof(servo_settings_t))) == 0)
        return;

    settings_register(&setting_details);
    spindle_id = spindle_register(&spindle, "ClearPath M-2");
}

#endif
