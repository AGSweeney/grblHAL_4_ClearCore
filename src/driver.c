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
#include "grbl/state_machine.h"
#include "grbl/task.h"

#define F_CPU_HZ       120000000UL
#define HLFB_SAMPLES   25                  // HLFB filter: 5 ms
#define ESTOP_HOLD     (CC_SAMPLE_HZ / 4)  // Motors hold position for 250 ms before they are disabled
#define READY_TIMEOUT  (CC_SAMPLE_HZ * 10) // Maximum wait for motors before motion: 10 s
#define US_PER_SAMPLE  (1000000UL / CC_SAMPLE_HZ)
#define SAMPLES_PER_MS (CC_SAMPLE_HZ / 1000)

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

    cc_motor_enable(idx, on); // Enables interrupts.
}

/* Interrupt context */

// Enabled and, for axes with motor fault detection on, HLFB good.
static bool motors_ready (void)
{
    uint_fast8_t idx = N_AXIS;

    do {
        idx--;
        if(!cc_motor_enabled(idx) || (bit_istrue(settings.motor_fault_enable.mask, bit(idx)) && bit_isfalse(motor_ready.bits, bit(idx))))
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

        bool enabled = cc_motor_enabled(idx),
             monitored = bit_istrue(settings.motor_fault_enable.mask, bit(idx)),
             requested = bit_istrue(motor_request.bits, bit(idx)),
             was_ready = bit_istrue(motor_ready.bits, bit(idx)),
             good = enabled && (!monitored || cc_motor_hlfb(idx));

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

// Steps stop in this sample, the motors hold and are then disabled, also when the circuit is
// closed again before that. The core latches the alarm.
static void estop_poll (void)
{
    bool active = estop_input();

    if(active != estop) {
        estop = active;
        if(active) {
            estop_hold = ESTOP_HOLD;
            step_clock_stop();
            wait_ready = false;
            estop_event();
        }
    }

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

static void steps_output (void)
{
    uint_fast8_t idx = N_AXIS;

    do {
        idx--;
        int32_t steps = step_clock_take(idx);
        if(steps)
            cc_motor_steps(idx, bit_istrue(settings.steppers.dir_invert.bits, bit(idx)) ? -steps : steps);
    } while(idx);
}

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

    if(IOInitDone)
        estop_poll();

    motors_poll();

    if(wait_ready && motors_ready())
        wait_ready = false;

    if(!wait_ready) {
        uint32_t events = step_clock_sample(hal.stepper.interrupt_callback);
        if(events > isr_events_max)
            isr_events_max = events;
    }
    steps_output();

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
    step_clock_start(STEP_CLOCK_HZ / 500);
}

// Steps already counted into sys.position are still output, within a sample or two.
static void stepper_go_idle (bool clear_signals)
{
    step_clock_stop();
    wait_ready = false;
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
    for(idx = 0; idx < N_AXIS; idx++) {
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
    hal.stream.write(estop ? "|ESTOP" : "");
    hal.stream.write("]" ASCII_EOL);
    isr_cycles_max = isr_events_max = sample_isr_max = sample_interval_max = 0;

    return Status_OK;
}

/* I/O: placeholders, no inputs or outputs other than the motors are handled yet */

static void limits_enable (bool on, axes_signals_t homing_cycle) {}

static limit_signals_t limits_get_state (void)
{
    return (limit_signals_t){0};
}

static control_signals_t control_get_state (void)
{
    return (control_signals_t){ .e_stop = estop || estop_hold, .motor_fault = motor_faults.bits != 0 };
}

static void coolantSetState (coolant_state_t mode) {}

static coolant_state_t coolantGetState (void)
{
    return (coolant_state_t){0};
}

/* Setup */

static void settings_changed (settings_t *settings, settings_changed_flags_t changed)
{
}

static bool driver_setup (settings_t *settings)
{
    cc_motors_init(N_AXIS);
#if ETHERNET_ENABLE
    enet_start();
#endif
    cc_estop_init();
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
    hal.coolant_cap.value = 0;
    hal.signals_cap.e_stop = On;
    hal.signals_cap.motor_fault = On;
    hal.motor_fault_cap.a.mask = AXES_BITMASK;

    hal.irq_enable = irq_enable;
    hal.irq_disable = irq_disable;
    hal.set_bits_atomic = bits_set_atomic;
    hal.clear_bits_atomic = bits_clear_atomic;
    hal.set_value_atomic = value_set_atomic;

    // Required by the core self-test. The library keeps direction changes clear of step pulses.
    hal.driver_cap.step_pulse_delay = On;

    static const sys_command_t command_list[] = {
        { "CCSTAT", report_stats, { .noargs = On }, { .str = "output step diagnostics, reset maximums" } },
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

    stream_connect(usb_stream_init());
    cc_sample_callback_set(sample_handler);

#include "grbl/plugins_init.h"

    return hal.version == 10;
}
