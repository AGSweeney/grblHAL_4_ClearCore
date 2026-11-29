/*
  driver.c - HAL for Teknic ClearCore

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

#include <string.h>

#include "driver.h"
#include "clearcore_shim.h"
#include "step_clock.h"
#if ETHERNET_ENABLE
#include "enet.h"
#endif
#if CCIO_ENABLE
#include "ccio.h"
#endif
#if LATHE_SPINDLE
#include <math.h>
#include "spindle_servo.h"
#include "grbl/motion_control.h"
#include "grbl/report.h"
#endif
#include "grbl/state_machine.h"
#include "grbl/planner.h"
#include "grbl/task.h"

#define F_CPU_HZ       120000000UL
#define HLFB_SAMPLES   25                  // HLFB filter: 5 ms
#define ESTOP_HOLD     (CC_SAMPLE_HZ / 4)  // Motors hold position for 250 ms before they are disabled
#define READY_TIMEOUT  (CC_SAMPLE_HZ * 10) // Maximum wait for motors before motion: 10 s
#define US_PER_SAMPLE  (1000000UL / CC_SAMPLE_HZ)
#define SAMPLES_PER_MS (CC_SAMPLE_HZ / 1000)

// Axis to motor connector (M-0..M-3), -1: no motor.
#if LATHE_SPINDLE
#if N_AXIS != 4
#error "Lathe build: N_AXIS must be 4 (X on M-0, Z on M-1, Y has no motor; the spindle and C are on M-2)"
#endif
// C (the 4th axis) steps M-2 through the spindle code, which also owns its enable: see steps_output().
#define C_AXIS_IDX AXIS3_IDX
static const int8_t axis_motor[N_AXIS] = { 0, -1, 1, -1 };
#define N_MOTORS 3
#else
static const int8_t axis_motor[N_AXIS] = { 0, 1, 2
#if N_AXIS > 3
    , 3
#endif
};
#define N_MOTORS N_AXIS
#endif

static bool IOInitDone = false;
static volatile uint32_t elapsed_ms = 0;
static volatile uint64_t samples = 0;
static volatile uint32_t sample_cycles = 0;
static struct {
    volatile uint32_t ms;
    volatile bool done;
    delay_callback_ptr callback;
} delay = {0};

static volatile bool wait_ready = false; // Hold the step clock until the motors are ready.
static volatile axes_signals_t motor_request = {0}, motor_ready = {0};
static volatile axes_signals_t motor_faults = {0};
static volatile bool estop = true;
static volatile uint32_t bank_probe = 0; // Samples left in which to read the upper bank, as a test of the check.
static volatile uint32_t estop_hold = 0; // Samples until the motors are disabled, 0 when done.
static volatile uint32_t isr_cycles_max = 0, isr_events_max = 0, sample_isr_max = 0;
// Interval between sample interrupts: one over 1.5 sample periods means a sample was missed.
static volatile uint32_t sample_interval_max = 0, samples_missed = 0;

// Foreground or interrupt context.
static void motor_enable (uint_fast8_t idx, bool on)
{
    uint32_t primask;

    if(on && (estop || estop_hold))
        return;

    primask = __get_PRIMASK();

    __disable_irq();
    if(bit_istrue(motor_request.bits, bit(idx)) != on) {
        motor_request.bits ^= bit(idx);
        motor_ready.bits &= ~bit(idx);
    }
    __set_PRIMASK(primask);

    if(axis_motor[idx] >= 0)
        cc_motor_enable(axis_motor[idx], on); // Enables interrupts.
#if LATHE_SPINDLE
    else if(idx == C_AXIS_IDX && on)
        driver_spindle_motor_enable(true); // C moves need M-2; only the spindle code disables it.
#endif
}

static void inputs_poll (void);

/* Interrupt context */

// Enabled and, for axes with motor fault detection on, HLFB good.
static bool motors_ready (void)
{
    uint_fast8_t idx = N_AXIS;

    do {
        idx--;
#if LATHE_SPINDLE
        // C steps M-2: a move waits for it like for the other motors (enabled by motor_enable()).
        if(idx == C_AXIS_IDX && bit_istrue(motor_request.bits, bit(idx)) && !cc_motor_enabled(SPINDLE_SERVO_MOTOR))
            return false;
#endif
        if(axis_motor[idx] < 0)
            continue;
        if(!cc_motor_enabled(axis_motor[idx]) || (bit_istrue(settings.motor_fault_enable.mask, bit(idx)) && bit_isfalse(motor_ready.bits, bit(idx))))
            return false;
    } while(idx);

    return true;
}

// A motor is ready when HLFB has been good for HLFB_SAMPLES after it was enabled, and has
// faulted when it then goes bad, or the library drops the enable, for as long.
// Not being ready is not a fault until motion has been held READY_TIMEOUT for it: the motor may
// be homing on enable, or not connected.
static void motors_poll (void)
{
    static uint8_t count[N_AXIS];
    static uint32_t held = 0;

    axes_signals_t faults = {0};
    uint_fast8_t idx = N_AXIS;

    held = wait_ready ? held + 1 : 0;

    do {
        idx--;

        int8_t motor = axis_motor[idx];

        if(motor < 0)
            continue;

        bool enabled = cc_motor_enabled(motor),
             monitored = bit_istrue(settings.motor_fault_enable.mask, bit(idx)),
             requested = bit_istrue(motor_request.bits, bit(idx)),
             was_ready = bit_istrue(motor_ready.bits, bit(idx)),
             good = enabled && (!monitored || cc_motor_hlfb(motor));

        if(!requested || !monitored || good == was_ready)
            count[idx] = 0;
        else if(++count[idx] >= HLFB_SAMPLES) {
            count[idx] = 0;
            if(good)
                motor_ready.bits |= bit(idx);
            else
                faults.bits |= bit(idx);
        }

        if(held >= READY_TIMEOUT && requested && !(enabled && (was_ready || !monitored)))
            faults.bits |= bit(idx);

    } while(idx);

    if(faults.bits && IOInitDone) {

        held = 0;

        // The core stops motion and reads back the fault signal from within the callback.
        motor_faults.bits = faults.bits;
        hal.control.interrupt_callback(hal.control.get_state());
        motor_faults.bits = 0;

        // Dropping the enable lets the reset that has to follow clear the motor by enabling it again.
        for(idx = 0; idx < N_AXIS; idx++) {
            if(bit_istrue(faults.bits, bit(idx)))
                motor_enable(idx, false);
        }
    }
}

static bool estop_input (void)
{
    return !cc_estop_closed() ^ settings.control_invert.e_stop;
}

// Blocked on another critical alarm the core would take the event for the reset that it waits for.
// It still sees the signal, and stays blocked while it is active.
static void estop_event (void)
{
    if(sys.driver_started && !(sys.blocking_event && state_get() == STATE_ALARM))
        hal.control.interrupt_callback(hal.control.get_state());
}

#if LATHE_SPINDLE
static volatile uint32_t spindle_stop_timeout = 0; // Samples left for the spindle E-stop ramp, 0 when done.
// Spindle synchronized motion (G33, G76) starts on the index: the step clock is held, then started
// at the fraction of the sample at which the commanded spindle angle crosses it. The core's own
// index wait is polled in the foreground, so its start would vary by the main loop's latency.
#define SYNC_WAIT_SAMPLES CC_SAMPLE_HZ   // At most 1 s, then start anyway (counted).
static volatile uint32_t sync_wait = 0;  // Samples left to wait for the index, 0: not waiting.
static volatile bool sync_capture = false;
static volatile uint32_t sync_starts = 0, sync_timeouts = 0;
static volatile float sync_first_phase = 0.0f; // Spindle steps into the revolution at the first Z step.
static volatile bool c_refused = false;        // C steps came while the spindle turned or was on: alarm.
static volatile uint32_t c_refusals = 0;
#endif

// Steps stop in this sample, the motors hold and are then disabled, also when the circuit is
// closed again before that. The core latches the alarm.
// Lathe build: the spindle ramps down at its acceleration and M-2 is then disabled, or after the
// ramp time plus a second if it has not stopped by then (stop category 1).
static void estop_poll (void)
{
    bool active = estop_input();

    if(active != estop) {
        estop = active;
        if(active) {
            estop_hold = ESTOP_HOLD;
            step_clock_stop();
            wait_ready = false;
#if LATHE_SPINDLE
            sync_wait = 0;
            spindle_servo_estop();
            spindle_stop_timeout = spindle_servo_stop_samples() + CC_SAMPLE_HZ;
#endif
            estop_event();
        }
    }

#if LATHE_SPINDLE
    if(spindle_stop_timeout && (spindle_servo_stopped() || --spindle_stop_timeout == 0)) {
        spindle_stop_timeout = 0;
        cc_motor_enable(SPINDLE_SERVO_MOTOR, false);
    }
    if(!estop && !estop_hold && !spindle_stop_timeout)
        spindle_servo_estop_clear();
#endif

    // The core may have lost the event to a reset in progress: it must not be left running.
    if(estop_hold == 1 && !(state_get() & (STATE_ALARM|STATE_ESTOP)))
        estop_event();

    if(estop_hold && --estop_hold == 0) {
        uint_fast8_t idx = N_AXIS;
        do {
            motor_enable(--idx, false);
        } while(idx);
    }
}

static void steps_output (int32_t spindle_steps)
{
    uint_fast8_t idx = N_AXIS;

    do {
        idx--;
        int32_t steps = step_clock_take(idx); // Also taken for an axis without a motor, to clear it.
#if LATHE_SPINDLE
        if(steps && idx == Z_AXIS && sync_capture) {
            sync_capture = false;
            sync_first_phase = spindle_servo_phase();
        }
#endif
#if LATHE_SPINDLE
        // C: M-2 steps while the spindle is stopped and off, moving the same angle as the spindle.
        // Otherwise they are dropped and the foreground raises an alarm (c_refused).
        if(steps && idx == C_AXIS_IDX) {
            if(spindle_servo_stopped() && !spindle_servo_programmed_on() && cc_motor_enabled(SPINDLE_SERVO_MOTOR)) {
                int32_t n = bit_istrue(settings.steppers.dir_invert.bits, bit(idx)) ? -steps : steps;
                spindle_servo_axis_steps(n);
                spindle_steps += n;
            } else
                c_refused = true;
        }
#endif
        if(steps && axis_motor[idx] >= 0)
            cc_motor_steps(axis_motor[idx], bit_istrue(settings.steppers.dir_invert.bits, bit(idx)) ? -steps : steps);
    } while(idx);

#if LATHE_SPINDLE
    if(spindle_steps)
        cc_motor_steps(SPINDLE_SERVO_MOTOR, spindle_steps);
#endif
}

#if LATHE_SPINDLE
// Foreground. Enabling is refused during the E-stop and its spindle ramp.
void driver_spindle_motor_enable (bool on)
{
    if(on && (estop || estop_hold || spindle_stop_timeout))
        return;

    cc_motor_enable(SPINDLE_SERVO_MOTOR, on);
}
#endif

// 5 kHz, from the TCC0 ISR just before the library refreshes the connectors.
static void sample_handler (void)
{
    static uint32_t prescale = SAMPLES_PER_MS;

    uint32_t now = DWT->CYCCNT, interval = now - sample_cycles;

    if(samples) {
        if(interval > sample_interval_max)
            sample_interval_max = interval;
        if(interval > F_CPU_HZ / CC_SAMPLE_HZ * 3 / 2)
            samples_missed++;
    }
    sample_cycles = now;
    samples++;

    if(bank_probe) {
        bank_probe--;
        (void)*(volatile const uint32_t *)0x40000;
    }

    if(--prescale == 0) {
        prescale = SAMPLES_PER_MS;
        elapsed_ms++;
        if(delay.ms && --delay.ms == 0)
            delay.done = true;
    }

    if(IOInitDone) {
        estop_poll();
        inputs_poll();
    }

    motors_poll();

    int32_t spindle_steps = 0;
#if LATHE_SPINDLE
    // First, so that a synchronized start below knows where in this sample the index falls.
    spindle_steps = spindle_servo_sample(cc_motor_enabled(SPINDLE_SERVO_MOTOR));
#endif

    if(wait_ready && motors_ready())
        wait_ready = false;

#if LATHE_SPINDLE
    if(sync_wait && !wait_ready) {
        uint32_t frac;
        if(spindle_servo_index_crossed(&frac)) {
            uint32_t delay = (uint32_t)(((uint64_t)frac * STEP_CLOCK_PER_SAMPLE) >> 16);
            step_clock_start(delay ? delay : 1);
            sync_wait = 0;
            sync_starts++;
            sync_capture = true;
        } else if(--sync_wait == 0) {
            step_clock_start(STEP_CLOCK_PER_SAMPLE);
            sync_timeouts++;
            sync_capture = true;
        }
    }
#endif

    if(!wait_ready) {
        uint32_t events = step_clock_sample(hal.stepper.interrupt_callback);
        if(events > isr_events_max)
            isr_events_max = events;
    }
    steps_output(spindle_steps);

    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;

    uint32_t cycles = DWT->CYCCNT - sample_cycles;
    if(cycles > isr_cycles_max)
        isr_cycles_max = cycles;
}

// Lowest priority: USB input, realtime commands and delay callbacks.
void PendSV_Handler (void)
{
    // Pended at the end of the sample interrupt, so normally runs as soon as it returns. TCC0 counts at
    // 500 kHz from the start of the sample: its count here is the whole interrupt plus any USB or GMAC work.
    TCC0->CTRLBSET.reg = TCC_CTRLBSET_CMD_READSYNC;
    while(TCC0->SYNCBUSY.bit.CTRLB || TCC0->SYNCBUSY.bit.COUNT);
    uint32_t count = TCC0->COUNT.reg * 2;
    if(count > sample_isr_max)
        sample_isr_max = count;

    usb_stream_poll();

    if(delay.done) {
        delay_callback_ptr callback = delay.callback;
        delay.done = false;
        delay.callback = NULL;
        if(callback)
            callback();
    }
}

/* Time */

static void driver_delay_ms (uint32_t ms, delay_callback_ptr callback)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    delay.done = false;
    delay.callback = ms ? callback : NULL;
    delay.ms = ms;
    __set_PRIMASK(primask);

    if(ms == 0) {
        if(callback)
            callback();
    } else if(callback == NULL) {
        while(delay.ms)
            task_execute(true);
    }
}

static uint32_t get_elapsed_ticks (void)
{
    return elapsed_ms;
}

static uint64_t get_micros (void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    uint64_t n = samples;
    uint32_t us = (DWT->CYCCNT - sample_cycles) / (F_CPU_HZ / 1000000UL);
    __set_PRIMASK(primask);

    return n * US_PER_SAMPLE + (us < US_PER_SAMPLE ? us : US_PER_SAMPLE - 1);
}

/* Interrupt control and atomics */

static volatile uint32_t irq_nesting = 0;

static void irq_disable (void)
{
    __disable_irq();
    irq_nesting++;
}

static void irq_enable (void)
{
    if(irq_nesting == 0 || --irq_nesting == 0)
        __enable_irq();
}

static void bits_set_atomic (volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    *ptr |= bits;
    __set_PRIMASK(primask);
}

static uint_fast16_t bits_clear_atomic (volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    uint_fast16_t prev = *ptr;
    *ptr = prev & ~bits;
    __set_PRIMASK(primask);

    return prev;
}

static uint_fast16_t value_set_atomic (volatile uint_fast16_t *ptr, uint_fast16_t value)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    uint_fast16_t prev = *ptr;
    *ptr = value;
    __set_PRIMASK(primask);

    return prev;
}

/* Stepper */

// Of the polarity settings only direction invert is used, the library drives the rest.
static void stepper_enable (axes_signals_t enable, bool hold)
{
    uint_fast8_t idx = N_AXIS;

    do {
        idx--;
        motor_enable(idx, bit_istrue(enable.bits, bit(idx)));
    } while(idx);
}

static void stepper_wake_up (void)
{
    // Do not start if a fault was raised while preparing to.
    if(estop || estop_hold || sys.rt_exec_alarm || (sys.rt_exec_state & EXEC_RESET))
        return;

    hal.stepper.enable((axes_signals_t){AXES_BITMASK}, false);
    wait_ready = true;

#if LATHE_SPINDLE
    plan_block_t *block = plan_get_current_block();
    if(block && block->spindle.state.synchronized && !block->condition.units_per_rev) {
        sync_wait = SYNC_WAIT_SAMPLES; // The sample interrupt starts the step clock on the index.
        return;
    }
#endif

    step_clock_start(STEP_CLOCK_HZ / 500);
}

// Steps already counted into sys.position are still output, within a sample or two.
static void stepper_go_idle (bool clear_signals)
{
    step_clock_stop();
    wait_ready = false;
#if LATHE_SPINDLE
    sync_wait = 0;
#endif
}

static void stepper_cycles_per_tick (uint32_t cycles_per_tick)
{
    step_clock_set_period(cycles_per_tick);
}

static void stepper_pulse_start (stepper_t *stepper)
{
    stepper->dir_changed.bits = 0;

    if(stepper->step_out.bits)
        step_clock_step(stepper->step_out.bits, stepper->dir_out.bits);
}

// $CCBANK=<s>: erase and write the scratch block about once a second for s seconds (default 600),
// to check under load that interrupts do not use the upper flash bank. $CCBANK=0 stops it.
// $CCBANK=P<s> also reads the upper bank from the sample interrupt for 10 s: the check must count it.
static uint32_t bank_test_left = 0, bank_test_errors = 0;

static void bank_test (void *data)
{
    static uint32_t ms = 0;

    if(bank_test_left && ++ms >= 1000) {
        ms = 0;
        bank_test_left--;
        if(!nvs_flash_scratch_test())
            bank_test_errors++;
        if(bank_test_left == 0)
            task_delete_systick(bank_test, NULL);
    }
}

static status_code_t bank_test_start (sys_state_t state, char *args)
{
    uint32_t s = 600;

    if(args && (*args == 'P' || *args == 'p')) { // $CCBANK=P: also read the upper bank from the sample interrupt
        bank_probe = 10 * CC_SAMPLE_HZ;
        args++;
    }
    if(args && *args) {
        float v;
        uint_fast8_t i = 0;
        if(!read_float(args, &i, &v) || v < 0.0f)
            return Status_BadNumberFormat;
        s = (uint32_t)v;
    }
    if(bank_test_left == 0 && s)
        task_add_systick(bank_test, NULL);
    bank_test_left = s;
    bank_test_errors = 0;

    return Status_OK;
}

// $CCPTR: function pointers in hal and grbl that point into the upper flash bank. Any of them
// that interrupts call must be in the lower bank (see tools/check_banks.py).
static status_code_t report_upper_pointers (sys_state_t state, char *args)
{
    static const struct { const char *name; const uint32_t *p; uint32_t n; } areas[] = {
        { "hal", (const uint32_t *)&hal, sizeof(hal) / 4 },
        { "grbl", (const uint32_t *)&grbl, sizeof(grbl) / 4 }
    };

    for(uint_fast8_t a = 0; a < sizeof(areas) / sizeof(areas[0]); a++) {
        for(uint32_t i = 0; i < areas[a].n; i++) {
            uint32_t v = areas[a].p[i];
            if((v & 1) && v >= 0x40000 && v < 0x80000) {
                hal.stream.write("[CCPTR:");
                hal.stream.write(areas[a].name);
                hal.stream.write("+");
                hal.stream.write(uitoa(i * 4));
                hal.stream.write("=");
                hal.stream.write(uitoa(v & ~1UL));
                hal.stream.write("]" ASCII_EOL);
            }
        }
    }

    return Status_OK;
}

// $CCSTAT: step output diagnostics
static status_code_t report_stats (sys_state_t state, char *args)
{
    uint_fast8_t idx;

    hal.stream.write("[CCSTAT:ISR us=");
    hal.stream.write(uitoa(isr_cycles_max / (F_CPU_HZ / 1000000UL)));
    hal.stream.write("|SAMPLE us=");
    hal.stream.write(uitoa(sample_isr_max));
    hal.stream.write("|LIB us=");
    hal.stream.write(uitoa(cc_sample_isr_max_cycles() / (F_CPU_HZ / 1000000UL)));
    hal.stream.write("|GAP us=");
    hal.stream.write(uitoa(sample_interval_max / (F_CPU_HZ / 1000000UL)));
    hal.stream.write("|MISS=");
    hal.stream.write(uitoa(samples_missed));
    hal.stream.write("|EV=");
    hal.stream.write(uitoa(isr_events_max));
    hal.stream.write("|OVR=");
    hal.stream.write(uitoa(step_clock_overruns()));
    for(idx = 0; idx < N_MOTORS; idx++) {
        int32_t position = cc_motor_position(idx);
        hal.stream.write("|M");
        hal.stream.write(uitoa(idx));
        hal.stream.write(position < 0 ? "=-" : "=");
        hal.stream.write(uitoa((uint32_t)(position < 0 ? -position : position)));
        hal.stream.write(cc_motor_carry(idx) ? ",carry" : "");
        hal.stream.write(cc_motor_enabled(idx) ? ",E" : ",-");
        hal.stream.write(cc_motor_hlfb(idx) ? "H," : "-,");
        hal.stream.write(uitoa(cc_motor_reversal_waits(idx)));
    }
    uint32_t pc, faults = nvs_flash_bank_faults(&pc);
    hal.stream.write("|BANK=");
    hal.stream.write(uitoa(faults));
    if(faults) {
        static const char hex[] = "0123456789abcdef";
        char s[9];
        for(int i = 0; i < 8; i++)
            s[i] = hex[(pc >> (28 - 4 * i)) & 0xF];
        s[8] = '\0';
        hal.stream.write("@");
        hal.stream.write(s);
    }
    hal.stream.write(bank_test_left ? "|BANKTEST" : "");
#if CCIO_ENABLE
    hal.stream.write("|CCIO=");
    hal.stream.write(uitoa(ccio_boards()));
    hal.stream.write(ccio_boards() ? (cc_ccio_link_ok() ? ",ok" : ",broken") : "");
#endif
    hal.stream.write(estop ? "|ESTOP" : "");
#if LATHE_SPINDLE
    int64_t sp = spindle_servo_position();
    hal.stream.write("|SP rpm=");
    hal.stream.write(ftoa(spindle_servo_rpm(), 1));
    hal.stream.write(",target=");
    hal.stream.write(ftoa(spindle_servo_target_rpm(), 1));
    hal.stream.write(",steps=");
    hal.stream.write(sp < 0 ? "-" : "");
    hal.stream.write(uitoa((uint32_t)(sp < 0 ? -sp : sp))); // Low 32 bits: enough for a bench check.
    hal.stream.write(spindle_stop_timeout ? ",ramp" : "");
    hal.stream.write(",phase=");
    hal.stream.write(ftoa(spindle_servo_phase(), 2));
    hal.stream.write(",epoch=");
    hal.stream.write(uitoa(spindle_servo_epoch()));
    hal.stream.write("|SYNC=");
    hal.stream.write(uitoa(sync_starts));
    hal.stream.write(",timeouts=");
    hal.stream.write(uitoa(sync_timeouts));
    hal.stream.write(",first=");
    hal.stream.write(ftoa(sync_first_phase, 2));
    float load = cc_motor_hlfb_percent(SPINDLE_SERVO_MOTOR);
    hal.stream.write("|LOAD=");
    hal.stream.write(load == CC_HLFB_UNKNOWN ? "?" : ftoa(load, 1));
    hal.stream.write("|C refused=");
    hal.stream.write(uitoa(c_refusals));
#endif
    hal.stream.write("]" ASCII_EOL);
    isr_cycles_max = isr_events_max = sample_isr_max = sample_interval_max = 0;

    return Status_OK;
}

#if LATHE_SPINDLE

// Status report field |SP:<z steps>,<spindle steps>,<phase epoch>: the Z position and the commanded
// spindle position taken together with interrupts off, so a sender (or tools/spindle_sync_test.py)
// can measure the pitch of synchronized motion while the parser is busy with it.
static on_realtime_report_ptr on_realtime_report = NULL;

static void write_int (stream_write_ptr stream_write, int64_t v)
{
    stream_write(v < 0 ? "-" : "");
    uint64_t u = v < 0 ? (uint64_t)-v : (uint64_t)v;
    if(u > 0xFFFFFFFFULL) { // uitoa is 32 bit: print the high part first.
        char low[11];
        uint32_t l = (uint32_t)(u % 1000000000ULL);
        stream_write(uitoa((uint32_t)(u / 1000000000ULL)));
        strcpy(low, uitoa(l));
        for(size_t n = strlen(low); n < 9; n++)
            stream_write("0");
        stream_write(low);
    } else
        stream_write(uitoa((uint32_t)u));
}

static void realtime_report (stream_write_ptr stream_write, report_tracking_flags_t report)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    int32_t z = sys.position[Z_AXIS];
    int64_t sp = spindle_servo_position();
    __set_PRIMASK(primask);

    stream_write("|SP:");
    write_int(stream_write, z);
    stream_write(",");
    write_int(stream_write, sp);
    stream_write(",");
    stream_write(uitoa(spindle_servo_epoch()));
    // Spindle load: M-2's HLFB measured torque, % of peak (signed), or ? without a PWM signal.
    float load = cc_motor_hlfb_percent(SPINDLE_SERVO_MOTOR);
    stream_write(",");
    if(load == CC_HLFB_UNKNOWN)
        stream_write("?");
    else
        write_int(stream_write, (int64_t)lroundf(load));

    if(on_realtime_report)
        on_realtime_report(stream_write, report);
}

// C axis, foreground.
// - C steps refused in the sample interrupt (the spindle turning or programmed on): stop and alarm.
// - Each time the spindle has turned under its ramp and is stopped again, with the machine idle, C
//   is set to the spindle's angle from the index, 0..360: C then reads the absolute angle, and a
//   thread pickup can be measured with it. The angle itself is never changed by this.
static on_execute_realtime_ptr on_execute_realtime = NULL;

static void c_axis_poll (sys_state_t state)
{
    if(c_refused) {
        c_refused = false;
        c_refusals++;
        mc_reset();
        system_set_exec_alarm(Alarm_MotorFault);
        report_message("C axis move refused: the spindle is turning or on (M5 first)", Message_Warning);
    }

    if(state == STATE_IDLE && spindle_servo_ran(false) && spindle_servo_stopped() && !spindle_servo_programmed_on() &&
        plan_get_current_block() == NULL) {

        float spr = spindle_servo_steps_per_rev(),
              steps = spindle_servo_phase(); // Motor steps from the index, 0..spr.

        if(bit_istrue(settings.steppers.dir_invert.bits, bit(C_AXIS_IDX)) && steps > 0.0f)
            steps = spr - steps; // C counts the other way round.

        int32_t c = (int32_t)lroundf(steps);
        if((float)c >= spr)
            c = 0;

        sys.position[C_AXIS_IDX] = c;
        sync_position();
        spindle_servo_ran(true);
    }

    if(on_execute_realtime)
        on_execute_realtime(state);
}

#endif

/* Inputs: polled every sample, filtered by the library (3 samples, 600 us) */

static volatile uint32_t inputs = 0;
static volatile bool hard_limits = false;

static limit_signals_t limits_get_state (void)
{
    limit_signals_t state = {0};

    state.min.x = !!(inputs & CC_IN_DI6);
    state.min.y = !!(inputs & CC_IN_DI7);
    state.min.z = !!(inputs & CC_IN_DI8);
#if N_AXIS > 3 && !LATHE_SPINDLE // The lathe's C axis has no limit input.
    state.min.a = !!(inputs & CC_IN_IO5);
#endif
    state.min.mask ^= settings.limits.invert.mask;

    return state;
}

// Hard limits are reported on activation while enabled, and not during homing, which polls them.
static void limits_enable (bool on, axes_signals_t homing_cycle)
{
    hard_limits = on && homing_cycle.mask == 0;
}

static control_signals_t control_get_state (void)
{
    control_signals_t signals = {0};

    signals.feed_hold = !!(inputs & CC_IN_A11);
    signals.cycle_start = !!(inputs & CC_IN_A12);
    signals.feed_hold ^= settings.control_invert.feed_hold;
    signals.cycle_start ^= settings.control_invert.cycle_start;
    signals.e_stop = estop || estop_hold;
    signals.motor_fault = motor_faults.bits != 0;

    return signals;
}

static bool probe_input (void *input)
{
    return !!(inputs & CC_IN_A10); // The core applies $6.
}

static void inputs_poll (void)
{
    static uint32_t limits_prev = 0, control_prev = 0;

    inputs = cc_inputs();

    limit_signals_t limits = limits_get_state();
    if(hard_limits && (limits.min.mask & ~limits_prev))
        hal.limits.interrupt_callback(limits);
    limits_prev = limits.min.mask;

    control_signals_t control = control_get_state();
    uint32_t events = (control.feed_hold ? 1 : 0) | (control.cycle_start ? 2 : 0);
    if((events & ~control_prev) && sys.driver_started)
        hal.control.interrupt_callback(control);
    control_prev = events;
}

#if !LATHE_SPINDLE // The lathe build has the servo spindle on M-2 instead (spindle_servo.c).

/* Spindle: speed as a 4-20 mA (or 0-20 mA) reference on IO-0, using the core's PWM spindle
   calculations with a 4096 step range. Enable IO-1, direction IO-2. */

#define SPINDLE_RANGE 4096

static spindle_pwm_t spindle_pwm;

static void spindle_out (spindle_ptrs_t *spindle, bool on)
{
    spindle->context.pwm->flags.enable_out = on;
    cc_output(1, on ^ spindle->context.pwm->settings->invert.on);
}

static void spindle_dir (spindle_ptrs_t *spindle, bool ccw)
{
    cc_output(2, ccw ^ spindle->context.pwm->settings->invert.ccw);
}

static void spindle_current (uint_fast16_t value)
{
    cc_analog_out_ua(SPINDLE_CURRENT_MIN_UA + (uint32_t)(SPINDLE_CURRENT_MAX_UA - SPINDLE_CURRENT_MIN_UA) * value / SPINDLE_RANGE);
}

// Also called from the stepper interrupt (laser mode, spindle overrides in motion).
static void spindle_update_pwm (spindle_ptrs_t *spindle, uint_fast16_t pwm_value)
{
    if(pwm_value == spindle->context.pwm->off_value) {
        if(spindle->context.pwm->flags.rpm_controlled)
            spindle_out(spindle, false);
        spindle_current(spindle->context.pwm->off_value);
    } else {
        spindle_current(pwm_value);
        if(!spindle->context.pwm->flags.enable_out && spindle->context.pwm->flags.rpm_controlled)
            spindle_out(spindle, true);
    }
}

static uint_fast16_t spindle_get_pwm (spindle_ptrs_t *spindle, float rpm)
{
    return spindle->context.pwm->compute_value(spindle->context.pwm, rpm, false);
}

static void spindle_set_state_ (spindle_ptrs_t *spindle, spindle_state_t state, float rpm)
{
    if(!state.on) {
        spindle_out(spindle, false);
        // Direction off too: nothing stays on when the spindle is stopped (M3/M4 set it again
        // before enabling).
        spindle_dir(spindle, false);
        spindle_current(spindle->context.pwm->off_value);
    } else {
        spindle_dir(spindle, state.ccw);
        if(rpm == 0.0f && spindle->context.pwm->flags.rpm_controlled) {
            spindle_out(spindle, false);
            spindle_current(spindle->context.pwm->off_value);
        } else {
            spindle_out(spindle, true);
            spindle_update_pwm(spindle, spindle->context.pwm->compute_value(spindle->context.pwm, rpm, false));
        }
    }
}

static spindle_state_t spindle_get_state (spindle_ptrs_t *spindle)
{
    spindle_state_t state = {0};

    state.on = spindle->context.pwm->flags.enable_out || (spindle->param && spindle->param->state.on);
    state.ccw = spindle->param && spindle->param->state.ccw;

    return state;
}

static bool spindle_config (spindle_ptrs_t *spindle)
{
    if(spindle == NULL)
        return false;

    // The PWM period becomes SPINDLE_RANGE whatever $33 (PWM frequency) is set to.
    bool ok = spindle_precompute_pwm_values(spindle, &spindle_pwm, &settings.pwm_spindle,
                                           (uint32_t)(settings.pwm_spindle.pwm_freq * SPINDLE_RANGE));
    spindle_update_caps(spindle, ok ? &spindle_pwm : NULL);

    return ok;
}

static spindle_id_t spindle_id = -1;

#endif // !LATHE_SPINDLE

/* Coolant: IO-3 flood, IO-4 mist */

static coolant_state_t coolant = {0};

static void coolantSetState (coolant_state_t mode)
{
    coolant.flood = mode.flood;
    coolant.mist = mode.mist;
    cc_output(3, mode.flood ^ settings.coolant.invert.flood);
    cc_output(4, mode.mist ^ settings.coolant.invert.mist);
}

static coolant_state_t coolantGetState (void)
{
    return coolant;
}

/* $PINS: the connectors in use, with their ClearCore labels */

typedef struct {
    pin_function_t function;
    pin_group_t group;
    const char *port;
    uint8_t pin;
    bool output;
    const char *description;
} board_pin_t;

static const board_pin_t board_pins[] = {
#if LATHE_SPINDLE
    { Output_StepX, PinGroup_StepperStep, "M-", 0, true, "step (B)" },
    { Output_DirX, PinGroup_StepperDir, "M-", 0, true, "direction (A)" },
    { Output_StepperEnableX, PinGroup_StepperEnable, "M-", 0, true, "enable" },
    { Input_MotorFaultX, PinGroup_Motor_Fault, "M-", 0, false, "HLFB" },
    { Output_StepZ, PinGroup_StepperStep, "M-", 1, true, "step (B)" },
    { Output_DirZ, PinGroup_StepperDir, "M-", 1, true, "direction (A)" },
    { Output_StepperEnableZ, PinGroup_StepperEnable, "M-", 1, true, "enable" },
    { Input_MotorFaultZ, PinGroup_Motor_Fault, "M-", 1, false, "HLFB" },
    { Output_SpindleOn, PinGroup_SpindleControl, "M-", 2, true, "servo spindle step, direction, enable" },
    { Input_LimitX, PinGroup_Limit, "DI-", 6, false, NULL },
    { Input_LimitZ, PinGroup_Limit, "DI-", 8, false, NULL },
    { Input_EStop, PinGroup_Control, "A-", 9, false, "normally closed" },
    { Input_Probe, PinGroup_Probe, "A-", 10, false, NULL },
    { Input_FeedHold, PinGroup_Control, "A-", 11, false, NULL },
    { Input_CycleStart, PinGroup_Control, "A-", 12, false, NULL },
    { Output_CoolantFlood, PinGroup_Coolant, "IO-", 3, true, NULL },
    { Output_CoolantMist, PinGroup_Coolant, "IO-", 4, true, NULL }
#else
    { Output_StepX, PinGroup_StepperStep, "M-", 0, true, "step (B)" },
    { Output_DirX, PinGroup_StepperDir, "M-", 0, true, "direction (A)" },
    { Output_StepperEnableX, PinGroup_StepperEnable, "M-", 0, true, "enable" },
    { Input_MotorFaultX, PinGroup_Motor_Fault, "M-", 0, false, "HLFB" },
    { Output_StepY, PinGroup_StepperStep, "M-", 1, true, "step (B)" },
    { Output_DirY, PinGroup_StepperDir, "M-", 1, true, "direction (A)" },
    { Output_StepperEnableY, PinGroup_StepperEnable, "M-", 1, true, "enable" },
    { Input_MotorFaultY, PinGroup_Motor_Fault, "M-", 1, false, "HLFB" },
    { Output_StepZ, PinGroup_StepperStep, "M-", 2, true, "step (B)" },
    { Output_DirZ, PinGroup_StepperDir, "M-", 2, true, "direction (A)" },
    { Output_StepperEnableZ, PinGroup_StepperEnable, "M-", 2, true, "enable" },
    { Input_MotorFaultZ, PinGroup_Motor_Fault, "M-", 2, false, "HLFB" },
#if N_AXIS > 3
    { Output_StepA, PinGroup_StepperStep, "M-", 3, true, "step (B)" },
    { Output_DirA, PinGroup_StepperDir, "M-", 3, true, "direction (A)" },
    { Output_StepperEnableA, PinGroup_StepperEnable, "M-", 3, true, "enable" },
    { Input_MotorFaultA, PinGroup_Motor_Fault, "M-", 3, false, "HLFB" },
    { Input_LimitA, PinGroup_Limit, "IO-", 5, false, NULL },
#endif
    { Input_LimitX, PinGroup_Limit, "DI-", 6, false, NULL },
    { Input_LimitY, PinGroup_Limit, "DI-", 7, false, NULL },
    { Input_LimitZ, PinGroup_Limit, "DI-", 8, false, NULL },
    { Input_EStop, PinGroup_Control, "A-", 9, false, "normally closed" },
    { Input_Probe, PinGroup_Probe, "A-", 10, false, NULL },
    { Input_FeedHold, PinGroup_Control, "A-", 11, false, NULL },
    { Input_CycleStart, PinGroup_Control, "A-", 12, false, NULL },
    { Output_SpindlePWM, PinGroup_SpindlePWM, "IO-", 0, true, "speed, 4-20 mA" },
    { Output_SpindleOn, PinGroup_SpindleControl, "IO-", 1, true, NULL },
    { Output_SpindleDir, PinGroup_SpindleControl, "IO-", 2, true, NULL },
    { Output_CoolantFlood, PinGroup_Coolant, "IO-", 3, true, NULL },
    { Output_CoolantMist, PinGroup_Coolant, "IO-", 4, true, NULL }
#endif
};

static void enumerate_pins (bool low_level, pin_info_ptr pin_info, void *data)
{
    static xbar_t pin;
    uint32_t id = 0;

    for(uint_fast8_t i = 0; i < sizeof(board_pins) / sizeof(board_pins[0]); i++) {
        memset(&pin, 0, sizeof(pin));
        pin.id = id++;
        pin.function = board_pins[i].function;
        pin.group = board_pins[i].group;
        pin.port = (void *)board_pins[i].port;
        pin.pin = board_pins[i].pin;
        pin.description = board_pins[i].description;
        pin.mode.input = !board_pins[i].output;
        pin.mode.output = board_pins[i].output;
        pin.mode.pwm = board_pins[i].group == PinGroup_SpindlePWM;
        pin_info(&pin, data);
    }
#if CCIO_ENABLE
    ccio_enumerate_pins(pin_info, data, &id);
#endif
}

/* Setup */

static void settings_changed (settings_t *settings, settings_changed_flags_t changed)
{
#if LATHE_SPINDLE
    spindle_servo_settings_changed();
#else
    if(IOInitDone && spindle_id >= 0)
        spindle_config(spindle_get_hal(spindle_id, SpindleHAL_Configured));
#endif
}

static bool driver_setup (settings_t *settings)
{
    cc_motors_init(N_MOTORS);
#if ETHERNET_ENABLE
    enet_start();
#endif
    cc_estop_init();
    cc_io_init();
    cc_analog_out_ua(SPINDLE_CURRENT_MIN_UA);
    driver_delay_ms(10, NULL); // Let the input settle: the core checks the E-stop when it starts.
    estop = !cc_estop_closed() ^ settings->control_invert.e_stop;

    IOInitDone = settings->version.id == 23;

    grbl.on_settings_changed(settings, (settings_changed_flags_t){0});

    hal.stepper.go_idle(true);

    return IOInitDone;
}

bool driver_init (void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    NVIC_SetPriority(PendSV_IRQn, (1U << __NVIC_PRIO_BITS) - 1);

    hal.info = "ClearCore";
    hal.driver_version = "261125";
    hal.driver_url = "https://github.com/AGSweeney/grblHAL_4_ClearCore";
    hal.board = BOARD_NAME;
    hal.board_url = BOARD_URL;
    hal.driver_setup = driver_setup;
    hal.f_mcu = F_CPU_HZ / 1000000UL;
    hal.f_step_timer = STEP_CLOCK_HZ;
    hal.rx_buffer_size = RX_BUFFER_SIZE;
    hal.max_step_rate = STEP_CLOCK_MAX_RATE;
    hal.step_us_min = 1.0f;
    hal.delay_ms = driver_delay_ms;
    hal.get_elapsed_ticks = get_elapsed_ticks;
    hal.get_micros = get_micros;
    hal.enumerate_pins = enumerate_pins;

    grbl.on_settings_changed = settings_changed;

    hal.stepper.wake_up = stepper_wake_up;
    hal.stepper.go_idle = stepper_go_idle;
    hal.stepper.enable = stepper_enable;
    hal.stepper.cycles_per_tick = stepper_cycles_per_tick;
    hal.stepper.pulse_start = stepper_pulse_start;

    hal.limits.enable = limits_enable;
    hal.limits.get_state = limits_get_state;
    hal.control.get_state = control_get_state;

    hal.coolant.set_state = coolantSetState;
    hal.coolant.get_state = coolantGetState;
    hal.coolant_cap.flood = hal.coolant_cap.mist = On;
#if LATHE_SPINDLE
    hal.limits_cap.min.x = hal.limits_cap.min.z = On;
#else
    hal.limits_cap.min.x = hal.limits_cap.min.y = hal.limits_cap.min.z = On;
#endif
#if N_AXIS > 3 && !LATHE_SPINDLE
    hal.limits_cap.min.a = On;
#endif
    hal.signals_cap.feed_hold = hal.signals_cap.cycle_start = On;

    hal.driver_cap.probe = probe_add(Probe_Default, 0xFF, IRQ_Mode_None, NULL, probe_input);

#if !LATHE_SPINDLE
    static const spindle_ptrs_t spindle = {
        .type = SpindleType_PWM,
        .ref_id = SPINDLE_PWM0,
        .config = spindle_config,
        .set_state = spindle_set_state_,
        .get_state = spindle_get_state,
        .get_pwm = spindle_get_pwm,
        .update_pwm = spindle_update_pwm,
        .cap = { .gpio_controlled = On, .variable = On, .laser = On, .direction = On }
    };
    spindle_id = spindle_register(&spindle, "4-20 mA");
#endif
    hal.signals_cap.e_stop = On;
    hal.signals_cap.motor_fault = On;
#if LATHE_SPINDLE
    hal.motor_fault_cap.a.mask = X_AXIS_BIT | Z_AXIS_BIT;
#else
    hal.motor_fault_cap.a.mask = AXES_BITMASK;
#endif

    hal.irq_enable = irq_enable;
    hal.irq_disable = irq_disable;
    hal.set_bits_atomic = bits_set_atomic;
    hal.clear_bits_atomic = bits_clear_atomic;
    hal.set_value_atomic = value_set_atomic;

    // Required by the core self-test. The library keeps direction changes clear of step pulses.
    hal.driver_cap.step_pulse_delay = On;

    static const sys_command_t command_list[] = {
        { "CCSTAT", report_stats, { .noargs = On, .allow_blocking = On }, { .str = "output step diagnostics, reset maximums" } }, // Also in an E-stop alarm.
        { "CCPTR", report_upper_pointers, { .noargs = On }, { .str = "list hal and grbl function pointers into the upper flash bank" } },
        { "CCBANK", bank_test_start, { .allow_blocking = On }, { .str = "$CCBANK=<s> - test flash bank separation for s seconds" } }
    };
    static sys_commands_t commands = {
        .n_commands = sizeof(command_list) / sizeof(sys_command_t),
        .commands = command_list
    };
    system_register_commands(&commands);

    nvs_flash_init();
#if ETHERNET_ENABLE
    enet_init(); // Allocates its settings in NVS: before the core loads them.
#endif
#if CCIO_ENABLE
    ccio_init(); // After the other NVS allocations: reads its settings from flash by address.
#endif
#if LATHE_SPINDLE
    spindle_servo_init(); // After ccio_init: keeps the CCIO settings at their address.
#endif

    stream_connect(usb_stream_init());
    cc_sample_callback_set(sample_handler);

#if LATHE_SPINDLE
    on_realtime_report = grbl.on_realtime_report;
    grbl.on_realtime_report = realtime_report;
    on_execute_realtime = grbl.on_execute_realtime;
    grbl.on_execute_realtime = c_axis_poll;
#endif

#include "grbl/plugins_init.h"

    return hal.version == 10;
}
