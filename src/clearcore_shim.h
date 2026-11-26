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

void cc_usb_open (void);
bool cc_usb_connected (void);
int32_t cc_usb_getc (void);                           // -1 when empty. One context at a time.
uint32_t cc_usb_tx_free (void);
void cc_usb_putc (uint8_t c);                         // Only when cc_usb_tx_free() > 0.

#ifdef __cplusplus
}
#endif
