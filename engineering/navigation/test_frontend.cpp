/* SPDX-License-Identifier: GPL-3.0-or-later
 * C++20 integration tests through the simulated drivers and lag buffer. */
#include "observe10.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(test)                                                                                \
    do {                                                                                           \
        if (!(test)) {                                                                             \
            fprintf(stderr, "frontend %d %s line %d failed: %s\n", OT_NAV_DIM, __func__, __LINE__, \
                    #test);                                                                        \
            exit(EXIT_FAILURE);                                                                    \
        }                                                                                          \
    } while (0)

static const O10Truth level = {.q = {1., 0., 0., 0.}, .specific_force = {0., 0., -9.80665}};
static bool tick(O10State *s, unsigned k, const O10Truth *t, unsigned fault, double pa)
{
    double p[3], v[3], q[4], w[3];
    return o11_step_air(s, k, t, fault, pa, p, v, q, w);
}

#if OT_NAV_DIM != 15
/* Set the nominal pose for this isolated instrument check. cos(roll) equals
 * the down component of the rangefinder axis at zero pitch and yaw. */
static void geometry(double down, double cosine, double expected)
{
    O10State s;
    O10Truth t = level;
    o10_reset(&s, 0);
    t.p[2] = s.nav.p[2] = down;
    t.q[0] = s.nav.q[0] = sqrt(.5 * (1. + cosine));
    t.q[1] = s.nav.q[1] = sqrt(.5 * (1. - cosine));
    t.specific_force[1] = -9.80665 * sqrt(1. - cosine * cosine);
    t.specific_force[2] = -9.80665 * cosine;
    CHECK(tick(&s, 0, &t, O10_NORMAL, 0.));
    const EkfInput *in = &s.history[0];
    CHECK(s.used == 1 && in->have_range == (expected > 0.));
    if (in->have_range) {
        double mm = in->range_m * 1000.;
        CHECK(fabs(mm - round(mm)) < 1.e-8);
        CHECK(fabs(in->range_m - expected) <= .0025);
        CHECK(in->range_m >= .15 && in->range_m <= 40.);
    } else {
        CHECK(!s.nav.accepted[EKF_RANGE] && !s.nav.rejected[EKF_RANGE]);
    }
}

/* Recompute directly from the saved pre-trigger state. A correction which
 * changes timestamps, omits a group or runs it twice must be observable. */
static void replay(const O10State *s, EkfState direct, unsigned count)
{
    CHECK(!s->used && count && count <= 4);
    CHECK(s->history[0].core.valid & OBS_BARO);
    CHECK(s->history[0].core.baro.us == s->now - 15000u);
    for (unsigned i = 0; i < count; ++i)
        CHECK(ot_ekf_step(&direct, &s->history[i]));
#define SAME(field) CHECK(!memcmp(direct.field, s->nav.field, sizeof direct.field))
    SAME(accepted);
    SAME(rejected);
    SAME(seen);
    SAME(cov);
    SAME(p);
    SAME(v);
    SAME(q);
    SAME(ba);
    SAME(bg);
    SAME(earth);
    SAME(body);
#if OT_NAV_DIM == 24
    SAME(wind);
#endif
#undef SAME
    CHECK(direct.terrain == s->nav.terrain && direct.fresh == s->nav.fresh);
}

/* A bad timestamp midway through replay must not publish a partially
 * corrected snapshot or make the lane available again on the next tick. */
static void failed_replay(void)
{
    O10State s;
    o10_reset(&s, 0);
    for (unsigned k = 0; k < 3; ++k)
        CHECK(tick(&s, k, &level, O10_NORMAL, 0.));
    CHECK(s.used == 3);
    s.history[1].core.imu.us = s.history[0].core.imu.us;
    CHECK(!tick(&s, 3, &level, O10_NORMAL, 0.));
    CHECK(s.latched && !s.available && s.reason == O10_FILTER && !s.used);
    CHECK(s.nav.now == 15000u && !s.nav.failed && !s.nav.accepted[EKF_BARO]);
    CHECK(!tick(&s, 4, &level, O10_NORMAL, 0.));
}
#endif

/* Straight motion at 20 m/s with known initial velocity. Range falls both
 * at a trigger and two frames into a lag window. Isolate failures by lane. */
static void flight(unsigned lane)
{
    O10State s;
    O10Truth t = level;
    o10_reset(&s, lane);
    t.v[0] = s.nav.v[0] = 20;
#if OT_NAV_DIM != 15
    EkfState start = s.nav;
    unsigned ranges = 0;
    uint32_t last_range = 0;
#endif
#if OT_NAV_DIM == 24
    unsigned pitots = 0;
    uint32_t last_pitot = 0;
    CHECK(s.air_density == 1.225);
#endif
    for (unsigned k = 0; k < 80; ++k) {
        unsigned fault = O10_NORMAL;
        if (lane == 1 && k == 4)
            fault = O10_DP_STALE;
        if (lane == 1 && k == 8)
            fault = O12_DP_IO;
        if (lane == 1 && k == 12)
            fault = O10_BARO_BAD;
        if (lane == 2 && (k == 20 || k == 30))
            fault = O10_IMU_IO;
        t.p[0] = .1 * (k + 1);
        double rho = k % 4u ? 1.225 : 1.1;
#if OT_NAV_DIM != 15
        if (k % 4u == 0)
            start = s.nav;
        unsigned before = s.used;
#endif
#if OT_NAV_DIM == 24
        s.air_density = rho;
#endif
        CHECK(tick(&s, k, &t, fault, 200. * rho) == (fault != O10_IMU_IO));
        if (fault == O10_DP_STALE)
            CHECK(s.status[O10_DP] == S_STALE);
        if (fault == O12_DP_IO)
            CHECK(s.status[O10_DP] == S_IO);
        if (lane == 1 && k == 15)
            CHECK(s.status[O10_BARO] == S_BAD);
#if OT_NAV_DIM != 15
        if (s.status[O10_BARO] == S_OK) {
            replay(&s, start, before + 1u);
            memset(&s.prior, 0, sizeof s.prior);
        }
        if (fault != O10_IMU_IO && s.bmp.busy) {
            CHECK(s.used && s.used <= 4);
            const EkfInput *in = &s.history[s.used - 1];
            CHECK(in->core.imu.us == k * 5000u);
            CHECK(in->have_range == (k % 10u == 0));
            if (in->have_range)
                CHECK(in->range_us == in->core.imu.us);
#if OT_NAV_DIM == 24
            CHECK(in->have_pitot == (s.status[O10_DP] == S_OK));
            if (in->have_pitot) {
                CHECK(in->pitot.us == in->core.imu.us && in->rho == rho);
                CHECK(in->pitot.pa == s.differential.pa);
            }
#else
            CHECK(!in->have_pitot);
#endif
        }
        if (k % 10u == 0 && fault != O10_IMU_IO) {
            ranges++;
            last_range = k * 5000u;
        }
        CHECK(s.nav.accepted[EKF_RANGE] == ranges && s.nav.seen[EKF_RANGE] == last_range);
        CHECK(!s.nav.rejected[EKF_RANGE] && !s.nav.rejected[EKF_PITOT]);
#if OT_NAV_DIM == 24
        if (k % 4u == 0 && (fault == O10_NORMAL || fault == O10_BARO_BAD)) {
            pitots++;
            last_pitot = k * 5000u;
        }
        CHECK(s.nav.accepted[EKF_PITOT] == pitots && s.nav.seen[EKF_PITOT] == last_pitot);
#else
        CHECK(!s.nav.accepted[EKF_PITOT]);
#endif
#endif
    }
    CHECK(s.nav.accepted[0] == (lane == 0 ? 20u : 19u));
    CHECK(s.available && !s.latched);
}

int main(void)
{
#if OT_NAV_DIM != 15
    geometry(0., .8, 2.5);
    geometry(-.1, .7, 3.);
    geometry(-1., .69, 0.);
    geometry(1.85, 1., .15);
    geometry(1.851, 1., 0.);
    geometry(-38., 1., 40.);
    geometry(-38.001, 1., 0.);
    failed_replay();
#endif
    for (unsigned i = 0; i < 3; ++i)
        flight(i);
    printf("PASS %d-state frontend, three lanes, delayed pressure and dropped samples\n",
           OT_NAV_DIM);
    return 0;
}
