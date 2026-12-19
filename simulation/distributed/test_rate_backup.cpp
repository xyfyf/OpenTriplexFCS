/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "nodes.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static D13RateSample level(unsigned tick, double speed)
{
    return D13RateSample{.tick = tick, .valid = true, .trusted = speed == 0.,
                           .primary = speed, .doppler = speed};
}

static D13RateBackup initial(unsigned frames)
{
    D13RateBackup state = {};
    for (unsigned k = 0; k < frames; ++k) {
        d13_rate_backup(&state, level(k, 0.));
        assert(state.anchored && !state.ready && !state.age);
        assert(state.clean == (k < D13_RATE_WINDOW ? k+1 : static_cast<unsigned>(D13_RATE_WINDOW)));
    }
    return state;
}

static void step_and_clear(double offset)
{
    D13RateBackup s = initial(50);
    for (unsigned k = 50; k < 150; ++k) {
        d13_rate_backup(&s, level(k, offset));
        assert(s.anchored && s.clean == 40 && s.age == k-49);
        assert(s.ready == (k >= 52) && !s.refusal && !s.recovered);
        assert(s.integrated == 0. && s.output == 0.);
    }
    d13_rate_backup(&s, level(150, 0.));
    assert(!s.ready && !s.age && s.anchored && s.recovered && !s.refusal);
    d13_rate_backup(&s, level(151, 0.));
    assert(!s.recovered && s.anchored && s.clean == 1u);
}

static void boundaries(void)
{
    D13RateBackup s = initial(39);
    d13_rate_backup(&s, level(39, .9));
    assert(!s.age && !s.clean);
    s = initial(40);
    d13_rate_backup(&s, level(40, .205));
    assert(!s.age && !s.clean);
    s = initial(40);
    for (unsigned i = 0; i < D13_RATE_LIMIT; ++i) {
        d13_rate_backup(&s, level(40+i, .206));
        assert(s.age == i+1u && !s.refusal);
    }
    d13_rate_backup(&s, level(40+D13_RATE_LIMIT, .206));
    assert(s.anchored && s.refusal && !s.ready && !s.age);
    for (unsigned test = 0; test < 8; ++test) {
        s = initial(40);
        for (unsigned k = 40; k < 43; ++k) d13_rate_backup(&s, level(k, .9));
        D13RateSample x = level(43, .9);
        if (test == 0) x.valid = false;
        if (test == 1) x.tick++;
        if (test == 2) x.accel = NAN;
        if (test == 3) x.accel = 35.;
        if (test == 4) x.primary = .84;
        if (test == 5) x.down = .00301;
        if (test == 6) x.doppler = NAN;
        if (test == 7) x.down = INFINITY;
        d13_rate_backup(&s, x);
        assert(s.refusal && !s.ready && !s.recovered && !s.age);
        assert(s.anchored == (test >= 4));
    }
}

static void persistent_origin(void)
{
    /* A biased first observation cannot qualify a common return to zero
     * as a new fault. A later clean window cannot recreate a missed start. */
    D13RateBackup s = {};
    for (unsigned k = 0; k < 99; ++k) {
        D13RateSample x = level(k, k < 50 ? .9 : 0.);
        x.trusted = true;
        d13_rate_backup(&s, x);
        assert(!s.anchored && !s.clean && !s.age);
    }
    s = initial(40);
    for (unsigned k = 40; k < 90; ++k) {
        D13RateSample x = level(k, 0.);
        if (k == 40) x.doppler = .5;
        d13_rate_backup(&s, x);
        assert(s.anchored && !s.ready);
    }
    assert(s.clean == 40);
    D13RateSample gap = level(90, 0.);
    gap.valid = false;
    d13_rate_backup(&s, gap);
    for (unsigned k = 91; k < 150; ++k) d13_rate_backup(&s, level(k, k < 143 ? 0. : .9));
    assert(!s.anchored && !s.ready);
}

static void acceleration_and_displacement(void)
{
    D13RateBackup s = initial(40);
    /* Synthetic 1 m/s^2 acceleration at the current endpoint, then constant.
     * The first integrated increment is half a sample. */
    double down = 0., prior = 0.;
    for (unsigned j = 0; j < 120; ++j) {
        double v = .0025 + (double)j*.005;
        down += .0025*(prior+v);
        prior = v;
        D13RateSample x = level(40+j, v+.9);
        x.accel = 1.;
        x.down = down;
        d13_rate_backup(&s, x);
        assert(s.age == j+1 && s.ready == (j>=2));
        assert(fabs(v-s.integrated) < 1.e-12 && fabs(v-s.output) < 1.e-12);
    }
    s = initial(40);
    for (unsigned j = 0; j < 40; ++j) {
        D13RateSample x = level(40+j, .9);
        x.down = .00005*(double)(j+1);
        d13_rate_backup(&s, x);
    }
    assert(s.ready && fabs(s.correction - .001) < 1.e-12);
}

int main(void)
{
    step_and_clear(.9);
    step_and_clear(-.9);
    boundaries();
    persistent_origin();
    acceleration_and_displacement();
    puts("Verified synthetic vertical rate witness, timeouts and common returns");
    return 0;
}
