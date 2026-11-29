/*
  spindle_servo.h - ClearPath-SD servo spindle on M-2 (lathe build)

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

#pragma once

#include <stdint.h>
#include <stdbool.h>

#define SPINDLE_SERVO_MOTOR 2 // M-2

// driver_init, after the other NVS allocations: settings $458/$459 and the spindle.
void spindle_servo_init (void);
// Foreground: recompute the ramp and speed limits from the settings.
void spindle_servo_settings_changed (void);

// Sample interrupt, once per sample: steps for M-2 in this sample (before direction invert).
// The speed is held at zero while the motor is not enabled.
int32_t spindle_servo_sample (bool motor_enabled);
// Sample interrupt: the E-stop became active. Ramps to zero, start requests are ignored until
// spindle_servo_estop_clear().
void spindle_servo_estop (void);
void spindle_servo_estop_clear (void);
bool spindle_servo_stopped (void);       // Speed is zero.
uint32_t spindle_servo_stop_samples (void); // Samples a ramp from the maximum speed to zero takes.

// Sample interrupt, after spindle_servo_sample(): true if the index (a whole revolution of the
// commanded angle) was crossed in this sample, with the fraction of the sample at which, Q16.
bool spindle_servo_index_crossed (uint32_t *fraction_q16);
float spindle_servo_phase (void);         // Steps into the revolution.
uint32_t spindle_servo_epoch (void);      // Increments whenever the angle stops being valid.

// C axis (the same motor while the spindle is stopped).
// Sample interrupt, after spindle_servo_sample(): M-2 motor steps from the C axis; they move the
// same angle, so the index stays put.
void spindle_servo_axis_steps (int32_t n);
// True if the spindle turned under its ramp, or the angle was reset, since the last call with
// clear: the C position must be set from the angle again.
bool spindle_servo_ran (bool clear);
bool spindle_servo_programmed_on (void);  // M3/M4 in effect.
float spindle_servo_steps_per_rev (void); // $458

// Provided by driver.c: enables or disables M-2. Enabling is refused while the E-stop is active.
void driver_spindle_motor_enable (bool on);

// $CCSTAT
int64_t spindle_servo_position (void);   // Steps sent since power-up.
float spindle_servo_rpm (void);          // Present (ramped) speed, signed: negative is CCW.
float spindle_servo_target_rpm (void);   // Signed.
