/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "nodes.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

enum { BOTH = D13_RATE_GUARD | D13_DUAL_WINDOW };

static D13Lane fresh(void)
{
    D13Lane lane = {};
    lane.generation = 1;
    v11_reset(&lane.vertical);
    return lane;
}

static C10Estimate step(D13Lane *lane, unsigned k, unsigned options, bool valid,
                        double primary, double doppler, double accel, bool tracker)
{
    /* Constant reference height is intentional. Even at 0.08 m/s these
     * short test ramps stay inside the 85 mm consistency threshold. */
    C10Estimate nav = {};
    nav.v[2] = primary;
    V11Pair pair = v11_instruments(k, 0., doppler);
    pair.local_down_m.valid = tracker;
    lane->height_source = D13_PRIMARY;
    lane->accel = valid ? accel : 0.;
    lane->quality = valid ? static_cast<unsigned>(D13_ACCEL_VALID) : 0u;
    d13_height(lane, options, k, valid, &pair, &nav);
    return nav;
}

static void exact_boundaries(void)
{
    D13Lane limit = fresh(), greater = fresh(), equal = fresh();
    for (unsigned k = 0; k <= 45; ++k) {
        double v = k >= 20 ? .045 : 0.;
        (void)step(&limit, k, BOTH, true, v, 0., 0., true);
        assert(limit.quality == D13_ACCEL_VALID);
        (void)step(&greater, k, BOTH, true, k < 20 ? 0. : nextafter(.045, 1.), 0., 0., true);
        assert(((greater.quality & D13_PRIMARY_STEP) != 0) == (k >= 22 && k < 40));
        (void)step(&equal, k, BOTH, true, k < 20 ? 0. : .05, 0., 0., true);
        assert(equal.height_source == D13_PRIMARY && equal.history.disagreement == 0);
    }
}

static void primary_and_gap(void)
{
    D13Lane lane = fresh(), gap = fresh(), lost = fresh();
    for (unsigned k = 0; k < 90; ++k) {
        double v = k < 20 ? 0. : -.08;
        C10Estimate nav = step(&lane, k, BOTH, k != 55, v, 0., 0., true);
        bool replaced = k >= 39 && k < 55;
        assert(((lane.quality & D13_PAIR_USED) != 0) == replaced);
        assert(nav.v[2] == (replaced ? 0. : v));
        assert(lane.height_source == (k < 39 ? D13_PRIMARY :
                                      k < 55 ? D13_REFERENCE : D13_UNAVAILABLE));
        /* A missing sample before the third indication discards the
         * earlier evidence. Reconstructing through the gap is forbidden. */
        (void)step(&gap, k, BOTH, k != 22, v, 0., 0., true);
        assert(!(gap.quality & (D13_PRIMARY_STEP | D13_PAIR_USED)));
        assert(gap.height_source == (k < 42 ? D13_PRIMARY : D13_UNAVAILABLE));
        (void)step(&lost, k, BOTH, true, v, 0., 0., k != 48);
        if (k >= 48) assert(lost.height_source == D13_UNAVAILABLE && !(lost.quality & D13_PAIR_USED));
    }
}

static void local_evidence(void)
{
    D13Lane both = fresh(), reference = fresh(), moving = fresh(), dropout = fresh();
    for (unsigned k = 0; k < 90; ++k) {
        double d = k < 20 ? 0. : .08;
        (void)step(&both, k, BOTH, true, d, d, 0., true);
        (void)step(&reference, k, BOTH, true, 0., d, 0., true);
        (void)step(&dropout, k, BOTH, true, d, k < 57 ? 0. : d, 0., true);
        if (k >= 22) {
            assert(both.height_source == D13_UNAVAILABLE && reference.height_source == D13_UNAVAILABLE);
            assert(!(both.quality & D13_PAIR_USED));
        }
        if (k == 22) {
            assert((both.quality & 3u) == 3 && (reference.quality & 3u) == D13_DOPPLER_STEP);
        }
        if (k == 58) assert(dropout.quality & D13_PAIR_USED);
        if (k >= 59) assert(dropout.height_source == D13_UNAVAILABLE);
        /* A common, genuine 1 m/s^2 acceleration produces a 0.1 m/s change
         * over the short window. The vertical velocity increment closes. */
        double speed = (double)k * .005;
        if (k < 70) {
            C10Estimate nav = {.v = {0., 0., speed}};
            V11Pair pair = v11_instruments(k, .5 * speed * speed, speed);
            moving.quality = D13_ACCEL_VALID;
            moving.accel = 1.;
            moving.primary_down = nav.p[2] = .5 * speed * speed;
            d13_height(&moving, BOTH, k, true, &pair, &nav);
            assert(moving.quality == D13_ACCEL_VALID && moving.height_source == D13_PRIMARY);
        }
    }
}

static void consecutive_faults(void)
{
    D13Lane renewed = fresh(), drift = fresh(), late = fresh();
    for (unsigned k = 0; k < 170; ++k) {
        bool disturbed = k >= 20 && k < 50;
        double rate = disturbed ? .08 : 0.;
        /* The position latch survives a return to agreement. Dropping
         * an active substitution must not instantly reselect it. */
        renewed.primary_down = drift.primary_down = late.primary_down = disturbed ? .18 : 0.;
        if (k == 88) late.primary_down = nextafter(.06, 1.);
        (void)step(&late, k, D13_RATE_GUARD, true, rate, 0., 0., true);
        assert(late.history.pair == (k >= 39 && k < 108));
        if (k == 88) assert(late.history.agreement == 0);
        /* After expiry, a new abrupt primary error needs all 20 samples
         * and fresh asymmetric evidence to obtain another permission. */
        if (k == 96) renewed.primary_down = .2;
        (void)step(&renewed, k, D13_RATE_GUARD, true, k < 110 ? rate : -.08, 0., 0., true);
        bool pair = (k >= 39 && k < 89) || k >= 129;
        assert(((renewed.quality & D13_PAIR_USED) != 0) == pair);
        if (k >= 89 && k < 129)
            assert(renewed.height_source == (k == 96 ? D13_UNAVAILABLE : D13_PRIMARY));
        if (k >= 89) assert(renewed.vertical.latched == 1u);
        /* Small successive reference errors evade the short increment
         * check. A completed primary episode cannot authorize them. */
        double doppler = k < 100 ? 0. : k < 130 ? .04 : .08;
        (void)step(&drift, k, D13_RATE_GUARD, true, rate, doppler, 0., true);
        assert(!(drift.quality & D13_DOPPLER_STEP));
        if (k >= 89)
            assert(drift.height_source == (k < 149 ? D13_PRIMARY : D13_UNAVAILABLE));
    }
}

static void dual_window(void)
{
    D13Lane short_only = fresh(), both = fresh();
    for (unsigned k = 0; k < 420; ++k) {
        double rate = k < 200 ? 0. : .01 * fmin(8., 1. + (double)((k - 200u) / 20u));
        (void)step(&short_only, k, D13_RATE_GUARD, true, rate, rate, 0., true);
        (void)step(&both, k, BOTH, true, rate, rate, 0., true);
        assert(short_only.quality == D13_ACCEL_VALID && short_only.height_source == D13_PRIMARY);
        assert(both.height_source == (k < 282 ? D13_PRIMARY : D13_UNAVAILABLE));
        if (k == 282) assert((both.quality & 3u) == 3);
    }
}

int main(void)
{
    exact_boundaries();
    primary_and_gap();
    local_evidence();
    consecutive_faults();
    dual_window();
    puts("Height monitor: thresholds, evidence, interruption, long window and shared drift passed");
    return 0;
}
