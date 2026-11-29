/*
  clearcore_shim.h - C interface to the C++ ClearCore library

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

// Must not include grblHAL core headers: they are not C++ safe.

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CC_SAMPLE_HZ 5000

void cc_sample_callback_set (void (*callback)(void)); // Called from the TCC0 ISR.

void cc_motors_init (uint32_t n);                     // M0.. in step and direction, external step mode.
void cc_motor_enable (uint32_t motor, bool on);
bool cc_motor_enabled (uint32_t motor);               // True 250 ms after enabling.
bool cc_motor_hlfb (uint32_t motor);                  // HLFB asserted, or PWM present.
// HLFB PWM duty, -100..100 % (ClearPath measured torque when HLFB is set to output it), or
// CC_HLFB_UNKNOWN when there is no PWM measurement (static HLFB, or none yet).
#define CC_HLFB_UNKNOWN -9999.0f
float cc_motor_hlfb_percent (uint32_t motor);
void cc_motor_steps (uint32_t motor, int32_t steps);  // Sample callback only, once per sample.
int32_t cc_motor_position (uint32_t motor);           // Steps sent.
int32_t cc_motor_carry (uint32_t motor);              // Steps requested but not sent yet.
uint32_t cc_motor_reversal_waits (uint32_t motor);

void cc_estop_init (void);
bool cc_estop_closed (void);                          // Filtered, 600 us. True: circuit closed.

uint32_t cc_sample_isr_max_cycles (void);             // Longest sample interrupt since the last call.

struct netif;
void cc_enet_setup (void);                            // lwIP and the network interface, once.
struct netif *cc_enet_netif (void);
bool cc_enet_link_up (void);
void cc_enet_poll (void);                             // Received frames and lwIP timers. Foreground.

// Inputs, filtered by the library (3 samples). Bit set: input active (pulled to ground).
#define CC_IN_DI6  (1U << 0)
#define CC_IN_DI7  (1U << 1)
#define CC_IN_DI8  (1U << 2)
#define CC_IN_A10  (1U << 3)
#define CC_IN_A11  (1U << 4)
#define CC_IN_A12  (1U << 5)
#define CC_IN_IO5  (1U << 6)

void cc_io_init (void);                               // DI-6..8, A-10..12, IO-5 inputs; IO-0 analog, IO-1..4 outputs.
uint32_t cc_inputs (void);
void cc_output (uint32_t io, bool on);                // IO-1 to IO-4.
void cc_analog_out_ua (uint32_t microamps);           // IO-0, 0 to 20000. Any context.

// CCIO-8 boards on COM-1. Pin: board * 8 + pin.
uint8_t cc_ccio_start (void);                         // Boot: finds the boards, closes the port if none.
void cc_ccio_pin_mode (uint32_t pin, bool output);
void cc_ccio_output (uint32_t pin, bool on);
uint64_t cc_ccio_inputs (void);                       // 0 while the link is broken.
bool cc_ccio_link_ok (void);
void cc_ccio_link_poll (void);                        // Foreground: clears the CCIO blink code when the link is back.

void cc_usb_open (void);
bool cc_usb_connected (void);
int32_t cc_usb_getc (void);                           // -1 when empty. One context at a time.
uint32_t cc_usb_tx_free (void);
void cc_usb_putc (uint8_t c);                         // Only when cc_usb_tx_free() > 0.

#ifdef __cplusplus
}
#endif
