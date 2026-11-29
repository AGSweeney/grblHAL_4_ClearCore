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
// Spindle sync without an encoder: the angle is the commanded one. The position within the revolution
// is tracked in Q32 steps; the index is at whole revolutions of that count (fixed, not reset by G33),
// and get_data()/reset_data() follow grblHAL's stepper spindle plugin: angular position in
// revolutions from the index at or before the reset, in the direction of rotation. The phase epoch
// counts the times the angle stopped being valid (M-2 disabled: E-stop, fault, $458 changed).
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

// Angle, sample interrupt owned: position in the revolution [0, spr_q) and whole revolutions.
static volatile int64_t phase_q = 0;
static volatile int32_t revs = 0;
static volatile int64_t spr_q = (int64_t)800 << 32;
static volatile bool crossed = false;    // The index was crossed in the last sample,
static volatile uint32_t crossed_frac = 0; // at this fraction of the sample, Q16.
static volatile bool ran = true;         // Turned by its ramp (or reset) since the C axis was last synced.
static volatile uint32_t epoch = 1;
static bool was_enabled = false;
static int32_t reset_revs = 0;
static int8_t reset_dir = 1;
static spindle_data_t spindle_data = {0};

static float rpm_q = 0.0f;               // rpm to steps per sample, Q32. Single precision: also used in interrupts.

static int64_t rpm_to_q (float rpm)
{
    return (int64_t)(rpm * rpm_q);
}

static float q_to_rpm (int64_t q)
{
    return rpm_q > 0.0f ? (float)q / rpm_q : 0.0f;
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
    crossed = false;

    if(!motor_enabled) {
        if(was_enabled)
            epoch++; // Free to turn by hand now: the angle is no longer known.
        was_enabled = false;
        v_now = 0;
        acc = 0;
        return 0;
    }
    was_enabled = true;

    int64_t v = v_now, t = estop ? 0 : v_target;

    if(v < t)
        v = (t - v) > dv ? v + dv : t;
    else if(v > t)
        v = (v - t) > dv ? v - dv : t;
    v_now = v;

    if(v) {
        ran = true;
        int64_t ph = phase_q + v;
        if(ph >= spr_q) {
            ph -= spr_q;
            revs++;
            crossed = true;
            crossed_frac = (uint32_t)(((v - ph) << 16) / v);
        } else if(ph < 0) {
            crossed_frac = (uint32_t)((phase_q << 16) / -v);
            ph += spr_q;
            revs--;
            crossed = true;
        }
        phase_q = ph;
    }

    acc += v;
    int32_t n = (int32_t)(acc >> FRAC_BITS); // Arithmetic shift: rounds toward minus infinity.
    acc -= (int64_t)n << FRAC_BITS;
    position += n;

    return n;
}

// Sample interrupt, after spindle_servo_sample(): motor steps for M-2 from the C axis (spindle
// stopped). They move the same angle, so the index stays at the same place on the spindle.
void spindle_servo_axis_steps (int32_t n)
{
    if(n == 0)
        return;

    int64_t ph = phase_q + ((int64_t)n << FRAC_BITS);
    int32_t r = revs;

    while(ph >= spr_q) {
        ph -= spr_q;
        r++;
    }
    while(ph < 0) {
        ph += spr_q;
        r--;
    }
    phase_q = ph;
    revs = r;
    position += n;
}

bool spindle_servo_ran (bool clear)
{
    bool r = ran;

    if(clear)
        ran = false;

    return r;
}

bool spindle_servo_programmed_on (void)
{
    return programmed.on;
}

float spindle_servo_steps_per_rev (void)
{
    return servo.steps_per_rev;
}

bool spindle_servo_index_crossed (uint32_t *fraction_q16)
{
    if(crossed && fraction_q16)
        *fraction_q16 = crossed_frac;

    return crossed;
}

float spindle_servo_phase (void)
{
    return (float)phase_q / (float)ONE;
}

uint32_t spindle_servo_epoch (void)
{
    return epoch;
}

// Any context. Revolutions since the index at or before the last reset_data(), increasing in
// either direction of rotation.
static float angle_since_reset (void)
{
    int32_t r;
    int64_t p;

    do {
        r = revs;
        p = phase_q;
    } while(r != revs || p != phase_q);

    float frac = (float)p / (float)spr_q,
          a = reset_dir > 0 ? (float)(r - reset_revs) + frac : (float)(reset_revs + 1 - r) - frac;

    return a > 0.0f ? a : 0.0f;
}

static spindle_data_t *spindle_get_data (spindle_data_request_t request)
{
    switch(request) {

        case SpindleData_Counters:
            {
                float a = angle_since_reset();
                spindle_data.index_count = (uint32_t)a;
                spindle_data.pulse_count = (uint32_t)(a * servo.steps_per_rev);
            }
            break;

        case SpindleData_RPM:
            {
                float rpm = q_to_rpm(v_now);
                spindle_data.rpm = rpm < 0.0f ? -rpm : rpm;
            }
            break;

        case SpindleData_AngularPosition:
            spindle_data.angular_position = angle_since_reset();
            break;

        case SpindleData_AtSpeed:
            spindle_data.state_programmed.at_speed = programmed.on && v_now == v_target;
            break;
    }

    return &spindle_data;
}

static void spindle_reset_data (void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    reset_revs = revs;
    reset_dir = v_now < 0 ? -1 : 1;
    __set_PRIMASK(primask);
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

    int64_t spr = (int64_t)((double)servo.steps_per_rev * (double)ONE);

    __disable_irq();
    dv = q > 0 ? q : 1;
    rpm_q = (float)((double)servo.steps_per_rev / 60.0 / (double)CC_SAMPLE_HZ * (double)ONE);
    if(spr != spr_q) { // A new resolution or gearing: the old angle means nothing.
        spr_q = spr > 0 ? spr : ONE;
        phase_q = 0;
        revs = 0;
        epoch++;
        ran = true; // The C axis takes the new angle.
    }
    __set_PRIMASK(primask);

    // C (the same motor) in degrees: $103 follows $458, so that C and the spindle angle agree.
    settings.axis[AXIS3_IDX].steps_per_mm = servo.steps_per_rev / 360.0f;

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
    // Writing $458/$459 does not raise on_settings_changed: apply them here.
    spindle_servo_settings_changed();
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
        .get_data = spindle_get_data,
        .reset_data = spindle_reset_data,
        .cap = { .variable = On, .direction = On, .at_speed = On, .rpm_range_locked = On, .gpio_controlled = On }
    };

    if((nvs_address = nvs_alloc(sizeof(servo_settings_t))) == 0)
        return;

    settings_register(&setting_details);
    spindle_id = spindle_register(&spindle, "ClearPath M-2");

    // Spindle synchronized motion (G33, G76) and feed per revolution (G95) from the commanded angle.
    hal.spindle_data.get = spindle_get_data;
    hal.spindle_data.reset = spindle_reset_data;
}

#endif
