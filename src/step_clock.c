/*
  step_clock.c - virtual step timer run from the 5 kHz sample interrupt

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

#include "step_clock.h"

static volatile bool running = false;
static int64_t remaining = 0; // Cycles to the next step event.
static uint32_t period = STEP_CLOCK_PER_SAMPLE;
static int32_t steps[STEP_CLOCK_AXES] = {0};
static volatile uint32_t overruns = 0;

void step_clock_start (uint32_t delay)
{
    remaining = delay;
    running = true;
}

void step_clock_stop (void)
{
    running = false;
}

bool step_clock_running (void)
{
    return running;
}

void step_clock_set_period (uint32_t cycles)
{
    period = cycles ? cycles : 1;
}

void step_clock_step (uint32_t step_bits, uint32_t dir_bits)
{
    uint32_t axis;

    for(axis = 0; step_bits && axis < STEP_CLOCK_AXES; axis++) {
        if(step_bits & 1)
            steps[axis] += dir_bits & 1 ? -1 : 1;
        step_bits >>= 1;
        dir_bits >>= 1;
    }
}

uint32_t step_clock_sample (void (*tick)(void))
{
    uint32_t events = 0;

    if(running) {

        remaining -= STEP_CLOCK_PER_SAMPLE;

        // The period set by tick() is the time to the next event, as for a timer reload.
        while(running && remaining <= 0) {
            if(events == STEP_CLOCK_MAX_EVENTS) {
                overruns++;
                remaining = 0;
                break;
            }
            tick();
            events++;
            remaining += period;
        }
    }

    return events;
}

int32_t step_clock_take (uint32_t axis)
{
    int32_t n = steps[axis];

    steps[axis] = 0;

    return n;
}

uint32_t step_clock_overruns (void)
{
    return overruns;
}
