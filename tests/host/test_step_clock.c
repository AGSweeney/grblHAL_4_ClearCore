/* PC test of src/step_clock.c. Build and run: see tests/host/run.ps1 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../src/step_clock.h"

static int fails = 0;
#define CHECK(c) do { if(!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while(0)

/* Script: list of segments of n events at a period, like grblHAL segments. */
typedef struct { uint32_t n, period, step, dir; } seg_t;
static const seg_t *seg;
static uint32_t left, ticks;
static int64_t want[4];

static void tick (void)
{
    uint32_t i;

    ticks++;
    if(left == 0) {
        if(seg->n == 0 && seg->period == 0) {
            step_clock_stop();
            return;
        }
        step_clock_set_period(seg->period);
        left = seg->n;
        if(left == 0) { /* zero length segment */
            seg++;
            return;
        }
    }
    step_clock_step(seg->step, seg->dir);
    for(i = 0; i < 4; i++)
        if(seg->step & (1u << i))
            want[i] += seg->dir & (1u << i) ? -1 : 1;
    if(--left == 0)
        seg++;
}

static int64_t got[4];
static uint32_t max_events, max_abs;

static uint32_t run (const seg_t *script, uint32_t limit)
{
    uint32_t samples = 0, i;

    seg = script;
    left = ticks = max_events = max_abs = 0;
    memset(want, 0, sizeof(want));
    memset(got, 0, sizeof(got));
    step_clock_start(STEP_CLOCK_HZ / 500);
    while(step_clock_running() && samples < limit) {
        uint32_t e = step_clock_sample(tick);
        if(e > max_events)
            max_events = e;
        for(i = 0; i < 4; i++) {
            int32_t s = step_clock_take(i);
            if((uint32_t)abs(s) > max_abs)
                max_abs = (uint32_t)abs(s);
            got[i] += s;
        }
        samples++;
    }
    for(i = 0; i < 4; i++)
        CHECK(got[i] == want[i]);
    CHECK(samples < limit);

    return samples;
}

int main (void)
{
    uint32_t n, i, t, o;

    /* Delay before the first event is 2 ms = 10 samples. */
    static const seg_t one[] = { {1, 24000, 1, 0}, {0} };
    n = run(one, 1000);
    CHECK(got[0] == 1 && n == 11); /* event in sample 10, stop in 11 */

    /* Rate accuracy with a period that does not divide the sample: 7 kHz for 10 s. */
    static const seg_t frac[] = { {70000, STEP_CLOCK_HZ / 7000, 1, 1}, {0} };
    n = run(frac, 100000);
    CHECK(got[0] == -70000);
    CHECK(n > 49990 && n < 50030);

    /* Maximum rate on all axes never hits the limit. */
    static const seg_t fast[] = { {200000, STEP_CLOCK_HZ / STEP_CLOCK_MAX_RATE, 15, 5}, {0} };
    o = step_clock_overruns();
    n = run(fast, 100000);
    CHECK(step_clock_overruns() == o && max_events <= STEP_CLOCK_MAX_RATE / STEP_CLOCK_SAMPLE_HZ + 1);
    CHECK(n > 200000 * 5000 / STEP_CLOCK_MAX_RATE - 10 && n < 200000 * 5000 / STEP_CLOCK_MAX_RATE + 30);

    /* Too fast: time is dropped, steps are not. */
    static const seg_t over[] = { {100000, STEP_CLOCK_HZ / 400000 / 2, 1, 0}, {0} };
    run(over, 100000);
    CHECK(step_clock_overruns() > o && max_events == STEP_CLOCK_MAX_EVENTS && got[0] == 100000);
    o = step_clock_overruns();

    /* Recovery: no catching up after an overrun. */
    n = run(frac, 100000);
    CHECK(step_clock_overruns() == o && max_events <= 2);

    /* Very slow: 1 step per 30 s, cycle count near the 32 bit limit. */
    static const seg_t slow[] = { {2, 3600000000u, 2, 0}, {0} };
    n = run(slow, 1000000);
    CHECK(n > 299900 && n < 300100 && got[1] == 2);

    /* Reversal inside one sample, zero length segments, per axis direction. */
    static const seg_t rev[] = { {7, 2400, 1, 0}, {0, 2400, 0, 0}, {5, 2400, 3, 3}, {1, 1200, 8, 8}, {0} };
    run(rev, 1000);
    CHECK(got[0] == 2 && got[1] == -5 && got[3] == -1);

    /* Zero period must not hang the interrupt. */
    static const seg_t zero[] = { {10, 1, 1, 0}, {0} };
    run(zero, 1000);
    step_clock_set_period(0);

    /* Stop between samples, as from a reset: nothing more is output. */
    seg = fast; left = 0;
    step_clock_start(0);
    step_clock_sample(tick);
    step_clock_take(0);
    step_clock_stop();
    CHECK(step_clock_sample(tick) == 0 && step_clock_take(0) == 0);
    for(i = 1; i < 4; i++)
        step_clock_take(i);

    /* Random scripts. */
    srand(1);
    for(t = 0; t < 300; t++) {
        seg_t s[41];
        memset(s, 0, sizeof(s));
        for(i = 0; i < 40; i++) {
            s[i].n = (uint32_t)(rand() % 400);
            s[i].period = 1200 + (uint32_t)(rand() % 60000);
            s[i].step = (uint32_t)(rand() % 16);
            s[i].dir = (uint32_t)(rand() % 16);
        }
        o = step_clock_overruns();
        run(s, 1000000);
        CHECK(step_clock_overruns() == o && max_abs <= 21);
    }

    printf(fails ? "%d FAILED\n" : "OK\n", fails);

    return fails != 0;
}
