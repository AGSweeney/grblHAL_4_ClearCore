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

void cc_usb_open (void);
bool cc_usb_connected (void);
int32_t cc_usb_getc (void);                           // -1 when empty. One context at a time.
uint32_t cc_usb_tx_free (void);
void cc_usb_putc (uint8_t c);                         // Only when cc_usb_tx_free() > 0.

#ifdef __cplusplus
}
#endif
