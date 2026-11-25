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
#include "grbl/state_machine.h"
#include "grbl/task.h"

#define F_CPU_HZ       120000000UL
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

/* Interrupt context */

// 5 kHz, from the TCC0 ISR just before the library refreshes the connectors.
static void sample_handler (void)
{
    static uint32_t prescale = SAMPLES_PER_MS;

    sample_cycles = DWT->CYCCNT;
    samples++;

    if(--prescale == 0) {
        prescale = SAMPLES_PER_MS;
        elapsed_ms++;
        if(delay.ms && --delay.ms == 0)
            delay.done = true;
    }

    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}

// Lowest priority: USB input, realtime commands and delay callbacks.
void PendSV_Handler (void)
{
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

/* Motion and I/O: placeholders, no outputs are driven yet */

static void stepper_wake_up (void) {}
static void stepper_go_idle (bool clear_signals) {}
static void stepper_enable (axes_signals_t enable, bool hold) {}
static void stepper_cycles_per_tick (uint32_t cycles_per_tick) {}
static void stepper_pulse_start (stepper_t *stepper) {}

static void limits_enable (bool on, axes_signals_t homing_cycle) {}

static limit_signals_t limits_get_state (void)
{
    return (limit_signals_t){0};
}

static control_signals_t control_get_state (void)
{
    return (control_signals_t){0};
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
    hal.f_step_timer = F_CPU_HZ;
    hal.rx_buffer_size = RX_BUFFER_SIZE;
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

    hal.irq_enable = irq_enable;
    hal.irq_disable = irq_disable;
    hal.set_bits_atomic = bits_set_atomic;
    hal.clear_bits_atomic = bits_clear_atomic;
    hal.set_value_atomic = value_set_atomic;

    // Required by the core self-test. The library keeps direction changes clear of step pulses.
    hal.driver_cap.step_pulse_delay = On;

    nvs_flash_init();

    stream_connect(usb_stream_init());
    cc_sample_callback_set(sample_handler);

#include "grbl/plugins_init.h"

    return hal.version == 10;
}
