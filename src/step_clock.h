/*
  step_clock.h - virtual step timer run from the 5 kHz sample interrupt

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

// No hardware or grblHAL dependencies: also built by tests/host.

#pragma once

#include <stdint.h>
#include <stdbool.h>

#define STEP_CLOCK_HZ         120000000UL
#define STEP_CLOCK_SAMPLE_HZ  5000UL
#define STEP_CLOCK_PER_SAMPLE (STEP_CLOCK_HZ / STEP_CLOCK_SAMPLE_HZ)
#define STEP_CLOCK_MAX_RATE   200000UL // Step events per second.
#define STEP_CLOCK_MAX_EVENTS 45       // Per sample, some headroom over the 40 at the maximum rate.
#define STEP_CLOCK_AXES       4

// Any context, except that start may only be called when stopped.
void step_clock_start (uint32_t delay);
void step_clock_stop (void);
bool step_clock_running (void);

// Called from tick().
void step_clock_set_period (uint32_t cycles);
void step_clock_step (uint32_t step_bits, uint32_t dir_bits); // Direction bit set: negative.

// Sample interrupt. Runs tick() for each step event due, returns the number of events.
uint32_t step_clock_sample (void (*tick)(void));
// Net steps accumulated for the axis since last called.
int32_t step_clock_take (uint32_t axis);

// Samples in which time was dropped since more events were due than allowed. No steps are lost.
uint32_t step_clock_overruns (void);
