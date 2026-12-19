/* SPDX-License-Identifier: GPL-3.0-or-later
 * Black-box tests of the C interface. All observations are synthetic. */
#include "eskf.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static_assert(EKF_EARTH == 15 && EKF_BODY == 18 && EKF_TERRAIN == 21 && EKF_WIND == 22,
              "error-state layout");
static_assert(sizeof(((EkfState *)0)->cov) == OT_NAV_DIM * OT_NAV_DIM * sizeof(double),
              "full double covariance");

#define CHECK(test)                                                                                \
    do {                                                                                           \
        if (!(test)) {                                                                             \
            fprintf(stderr, "ESKF%d %s line %d failed: %s\n", OT_NAV_DIM, __func__, __LINE__,      \
                    #test);                                                                        \
            exit(EXIT_FAILURE);                                                                    \
        }                                                                                          \
    } while (0)
#define BIT(group) (1u << (group))

static const NavOrigin home = {300000000, 1100000000, 100000, .8660254f, 101325, {22, 0, 41}};
static const double gravity = 9.80665;
enum { PERIOD_US = 5000, WEEK_MS = 604800000 };

/* Test positive definiteness by eliminating trailing Schur complements.
 * A positive diagonal alone would miss a bad correlation. */
static void check_state(const EkfState *s)
{
    double a[OT_NAV_DIM][OT_NAV_DIM], n = 0;
    CHECK(s->started && !s->failed);
    for (unsigned i = 0; i < 4; ++i)
        n += s->q[i] * s->q[i];
    CHECK(fabs(n - 1) < 1e-10);
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(isfinite(s->p[i]) && isfinite(s->v[i]));
        CHECK(isfinite(s->ba[i]) && isfinite(s->bg[i]));
        CHECK(isfinite(s->earth[i]) && isfinite(s->body[i]));
    }
    CHECK(isfinite(s->terrain));
#if OT_NAV_DIM == 24
    CHECK(isfinite(s->wind[0]) && isfinite(s->wind[1]));
#endif
    memcpy(a, s->cov, sizeof a);
    for (unsigned k = OT_NAV_DIM; k-- > 0;) {
        CHECK(isfinite(a[k][k]) && a[k][k] > 0);
        for (unsigned i = 0; i < k; ++i) {
            double x = s->cov[k][i];
            CHECK(isfinite(x) && fabs(x - s->cov[i][k]) <= 1e-12 * (1 + fabs(x)));
            double f = a[k][i] / a[k][k];
            for (unsigned j = 0; j <= i; ++j)
                a[i][j] -= f * a[k][j];
        }
    }
}

static EkfState initial(uint32_t now)
{
    EkfState s;
    CHECK(ot_ekf_init(&s, &home, now));
    CHECK(s.now == now && !s.fresh);
    check_state(&s);
    for (unsigned i = 0; i < 3; ++i)
        CHECK(s.earth[i] == home.field[i] && s.body[i] == 0);
    return s;
}

/* Default observation at rest, level and pointing north. */
static EkfInput sample(const EkfState *s, unsigned groups)
{
    EkfInput z = {};
    uint32_t t = s->now + PERIOD_US;
    z.core.valid = groups & (OBS_MAG | OBS_BARO | OBS_GPS);
    z.core.imu.us = z.core.mag.us = z.core.baro.us = t;
    z.core.imu.a[2] = (float)-gravity;
    z.core.baro.pa = home.p0;
    memcpy(z.core.mag.ut, home.field, sizeof home.field);
    z.core.gps = NavPvt{.tow_ms = (s->last_tow + 5u) % WEEK_MS,
                        .local_us = t,
                        .hacc_mm = 400,
                        .vacc_mm = 700,
                        .lat_e7 = home.lat0,
                        .lon_e7 = home.lon0,
                        .msl_mm = home.alt0_mm,
                        .sv = 10,
                        .fix = 3};
    z.have_range = (groups & BIT(EKF_RANGE)) != 0;
    z.range_us = t;
    z.range_m = 6;
    z.have_pitot = (groups & BIT(EKF_PITOT)) != 0;
    z.pitot.us = t;
    z.rho = 1.2;
    z.pitot.pa = 240;
    return z;
}

static void advance(EkfState *s, const EkfInput *z, unsigned expected)
{
    CHECK(ot_ekf_step(s, z));
    if (s->fresh != expected)
        fprintf(stderr, "t=%.6f s, expected mask %#x, got %#x\n", s->now * 1e-6, expected,
                s->fresh);
    CHECK(s->now == z->core.imu.us && s->fresh == expected);
    for (unsigned g = 0; g < EKF_GROUPS; ++g) {
        if (!(expected & BIT(g)))
            continue;
        CHECK(s->reason[g] == EKF_OK && s->seen[g] == s->now);
        CHECK(isfinite(s->nis[g]) && s->nis[g] >= 0);
    }
    check_state(s);
}

/* Compare named arrays only. C struct padding may differ across copies.
 * The optional block [first,end) is allowed to change, including its
 * cross covariances. The complementary principal submatrix must not. */
static void unchanged_except(const EkfState *a, const EkfState *b, unsigned first, unsigned end)
{
    CHECK(b->now == a->now && b->last_tow == a->last_tow);
    CHECK(b->gnss_age_us == a->gnss_age_us);
#define SAME(field) CHECK(memcmp(a->field, b->field, sizeof a->field) == 0)
    SAME(p);
    SAME(v);
    SAME(q);
    SAME(ba);
    SAME(bg);
    SAME(earth);
    SAME(body);
    if (first != EKF_TERRAIN)
        CHECK(b->terrain == a->terrain);
#if OT_NAV_DIM == 24
    if (first != EKF_WIND)
        SAME(wind);
#endif
    if (first == end) {
        SAME(accepted);
        SAME(seen);
        SAME(cov);
        return;
    }
#undef SAME
    for (unsigned i = 0; i < OT_NAV_DIM; ++i) {
        if (i >= first && i < end)
            continue;
        for (unsigned j = 0; j < OT_NAV_DIM; ++j)
            if (j < first || j >= end)
                CHECK(a->cov[i][j] == b->cov[i][j]);
    }
}

/* A rejected group must have exactly the same numerical effect as
 * omitting it, including any other valid updates. */
static void rejected(const EkfState *prior, EkfInput z, unsigned g, unsigned reason)
{
    EkfState a = *prior, b = *prior;
    EkfInput omit = z;
    if (g == EKF_RANGE)
        omit.have_range = false;
    else if (g == EKF_PITOT)
        omit.have_pitot = false;
    else
        omit.core.valid &= ~BIT(g);
    unsigned mask = omit.core.valid | (omit.have_range ? BIT(EKF_RANGE) : 0u) |
                    (omit.have_pitot ? BIT(EKF_PITOT) : 0u);
    advance(&a, &omit, mask);
    advance(&b, &z, mask);
    CHECK(b.reason[g] == reason && b.rejected[g] == prior->rejected[g] + 1u);
    if (reason == EKF_OUTLIER)
        CHECK(isfinite(b.nis[g]) && b.nis[g] > 0);
    unchanged_except(&a, &b, 0, 0);
}

static void fatal(const EkfState *prior, EkfInput z)
{
    EkfState s = *prior;
    CHECK(!ot_ekf_step(&s, &z) && s.failed && !s.fresh);
    unchanged_except(prior, &s, 0, 0);
    z = sample(prior, 0);
    CHECK(!ot_ekf_step(&s, &z) && s.failed);
    CHECK(ot_ekf_init(&s, &home, prior->now));
    advance(&s, &z, 0);
}

static void clocks_and_faults(void)
{
    NavOrigin bad = home;
    EkfState s;
    CHECK(!ot_ekf_init(NULL, &home, 0) && !ot_ekf_init(&s, NULL, 0));
    bad.field[1] = NAN;
    CHECK(!ot_ekf_init(&s, &bad, 0));
    /* Both valid clocks cross zero on the same tick. */
    s = initial(0u - 2u * PERIOD_US);
    EkfInput z = sample(&s, OBS_GPS);
    z.core.gps.tow_ms = WEEK_MS - 5u;
    advance(&s, &z, OBS_GPS);
    z = sample(&s, OBS_GPS);
    advance(&s, &z, OBS_GPS);
    CHECK(s.now == 0 && s.last_tow == 0 && s.accepted[EKF_GNSS] == 2);
    z = sample(&s, OBS_GPS);
    z.core.gps.tow_ms = 0;
    rejected(&s, z, EKF_GNSS, EKF_STALE);
    z.core.gps.tow_ms = WEEK_MS - 5u;
    rejected(&s, z, EKF_GNSS, EKF_STALE);
    z = sample(&s, 0);
    z.core.imu.us = s.now;
    fatal(&s, z);
    z.core.imu.us = s.now - PERIOD_US;
    fatal(&s, z);
    z = sample(&s, 0);
    z.core.imu.w[2] = NAN;
    fatal(&s, z);
    s.cov[0][1] = s.cov[1][0] = 2 * sqrt(s.cov[0][0] * s.cov[1][1]);
    fatal(&s, sample(&s, 0));

    /* Each variance is admissible, but their sum exceeds the numerical
     * limit for an innovation. Roll back the earlier barometer update. */
    s = initial(0);
    s.cov[EKF_EARTH][EKF_EARTH] = s.cov[EKF_BODY][EKF_BODY] = 6e11;
    EkfState prior = s;
    z = sample(&s, OBS_BARO | OBS_MAG);
    z.core.baro.pa += 20;
    CHECK(!ot_ekf_step(&s, &z) && s.failed && !s.fresh);
    CHECK(s.reason[EKF_MAG] == EKF_NUMERIC);
    unchanged_except(&s, &prior, 0, 0);
}

static void group_gating(void)
{
    EkfState s = initial(0);
    s.terrain = 6;
    const unsigned all = OBS_BARO | OBS_MAG | OBS_GPS | BIT(EKF_RANGE);
    EkfInput z = sample(&s, all);
    advance(&s, &z, all);
    z = sample(&s, all);
    --z.core.baro.us;
    rejected(&s, z, EKF_BARO, EKF_STALE);
    z = sample(&s, all);
    z.core.baro.pa += 400;
    rejected(&s, z, EKF_BARO, EKF_OUTLIER);
    z = sample(&s, all);
    z.core.mag.ut[0] += 1;
    z.core.mag.ut[2] *= -1;
    rejected(&s, z, EKF_MAG, EKF_OUTLIER);
    z.core.mag.ut[2] = NAN;
    rejected(&s, z, EKF_MAG, EKF_INVALID);
    z = sample(&s, all);
    z.core.gps.lat_e7 += 20;
    z.core.gps.vel_mm_s[2] = 10000;
    rejected(&s, z, EKF_GNSS, EKF_OUTLIER);
    z.core.gps.fix = 2;
    rejected(&s, z, EKF_GNSS, EKF_INVALID);
    z = sample(&s, all);
    z.range_m = 30;
    rejected(&s, z, EKF_RANGE, EKF_OUTLIER);
    z.range_m = -1;
    rejected(&s, z, EKF_RANGE, EKF_INVALID);

    /* Equal marginal innovations, opposite alignment with a known
     * correlation. Only the joint innovation can distinguish them. */
    s = initial(0);
    const unsigned n = VEL_ERR, e = VEL_ERR + 1;
    s.cov[n][n] = s.cov[e][e] = 1;
    s.cov[n][e] = s.cov[e][n] = .999;
    z = sample(&s, OBS_GPS);
    z.core.gps.vel_mm_s[0] = 2000;
    z.core.gps.vel_mm_s[1] = -2000;
    rejected(&s, z, EKF_GNSS, EKF_OUTLIER);
    z.core.gps.vel_mm_s[1] = 2000;
    advance(&s, &z, OBS_GPS);
    CHECK(s.v[0] > 1 && s.v[1] > 1);
}

static void vertical_observations(void)
{
    /* Falling MSL altitude and rising static pressure both mean down. */
    EkfState s = initial(0);
    EkfInput z = sample(&s, OBS_GPS);
    z.core.gps.msl_mm -= 1500;
    advance(&s, &z, OBS_GPS);
    CHECK(s.p[2] > 0 && s.p[2] < 1.5);

    /* A known down/roll correlation makes the pressure update inject a
     * body roll at an eastward heading. The resulting local frame reset
     * must also rotate the previously pure pitch / Y gyro bias column. */
    s = initial(0);
    s.q[0] = s.q[3] = sqrt(.5);
    s.cov[ROT_ERR][POS_ERR + 2] = s.cov[POS_ERR + 2][ROT_ERR] = .05;
    z = sample(&s, OBS_BARO);
    z.core.baro.pa += 50;
    advance(&s, &z, OBS_BARO);
    CHECK(s.p[2] > 0 && s.q[1] > 0 && fabs(s.q[2] - s.q[1]) < 1e-10);
    double pitch = s.cov[ROT_ERR + 1][BG_ERR + 1];
    double yaw = s.cov[ROT_ERR + 2][BG_ERR + 1];
    CHECK(pitch < 0 && yaw > 0 && fabs(yaw / pitch + s.q[1] / s.q[0]) < 1e-8);
}

static void inertial(void)
{
    EkfState s = initial(0);
    /* Eastward heading. Body-specific (+1,+2,-g) means (-2,+1,0) NED. */
    const double h = sqrt(.5);
    s.q[0] = s.q[3] = h;
    s.ba[0] = .125;
    s.bg[0] = .03125;
    for (unsigned i = 0; i < 200; ++i) {
        EkfInput z = sample(&s, 0);
        z.core.imu.a[0] = 1.125f;
        z.core.imu.a[1] = 2;
        z.core.imu.w[0] = .03125f;
        advance(&s, &z, 0);
    }
    CHECK(fabs(s.v[0] + 2) < 1e-6 && fabs(s.v[1] - 1) < 1e-6 && fabs(s.v[2]) < 1e-5);
    CHECK(fabs(s.p[0] + 1) < 1e-5 && fabs(s.p[1] - .5) < 1e-5);
    CHECK(s.cov[VEL_ERR][BA_ERR + 1] > 0 && s.cov[VEL_ERR + 1][BA_ERR] < 0);
    CHECK(s.cov[ROT_ERR][BG_ERR] < 0);
    /* A body roll after yaw distinguishes right and left composition. */
    for (unsigned i = 0; i < 100; ++i) {
        EkfInput z = sample(&s, 0);
        z.core.imu.w[0] = 1.03125f;
        advance(&s, &z, 0);
    }
    CHECK(fabs(s.q[0] - h * cos(.25)) < 1e-5 && fabs(s.q[3] - s.q[0]) < 1e-5);
    CHECK(fabs(s.q[1] - h * sin(.25)) < 1e-5 && fabs(s.q[2] - s.q[1]) < 1e-5);
}

/* Compare the covariance transport against the derivative of the public
 * one-step IMU map. Adding one input variance contributes d * f * f'
 * for the corresponding Jacobian column f. Identical process noise drops
 * out. A linearized I - skew(rotation) loses orthogonality at high rates. */
static void prediction_derivative(void)
{
    const double h = 1e-5, d = .01;
    EkfState start = initial(0), base = start;
    EkfInput z = sample(&start, 0);
    z.core.imu.us = 10000;
    z.core.imu.w[0] = 4;
    z.core.imu.w[1] = -6;
    z.core.imu.w[2] = 8;
    z.core.imu.a[0] = 3;
    z.core.imu.a[1] = -2;
    advance(&base, &z, 0);
    for (unsigned col = POS_ERR; col < NERR; ++col) {
        EkfState plus = start, minus = start, changed = start;
        if (col < VEL_ERR) {
            plus.p[col] = h;
            minus.p[col] = -h;
        } else if (col < ROT_ERR) {
            plus.v[col - VEL_ERR] = h;
            minus.v[col - VEL_ERR] = -h;
        } else if (col < BA_ERR) {
            plus.q[0] = minus.q[0] = cos(.5 * h);
            plus.q[1 + col - ROT_ERR] = sin(.5 * h);
            minus.q[1 + col - ROT_ERR] = -sin(.5 * h);
        } else if (col < BG_ERR) {
            plus.ba[col - BA_ERR] = h;
            minus.ba[col - BA_ERR] = -h;
        } else {
            plus.bg[col - BG_ERR] = h;
            minus.bg[col - BG_ERR] = -h;
        }
        changed.cov[col][col] += d;
        advance(&plus, &z, 0);
        advance(&minus, &z, 0);
        advance(&changed, &z, 0);
        double f[NERR] = {}, dq[4];
        for (unsigned i = 0; i < 4; ++i)
            dq[i] = (plus.q[i] - minus.q[i]) / h;
        for (unsigned i = 0; i < 3; ++i) {
            f[i] = (plus.p[i] - minus.p[i]) / (2 * h);
            f[VEL_ERR + i] = (plus.v[i] - minus.v[i]) / (2 * h);
            /* Twice the vector part of conjugate(q) times its derivative. */
            unsigned j = 1 + (i + 1) % 3, k = 1 + (i + 2) % 3;
            f[ROT_ERR + i] = base.q[0] * dq[1 + i] - base.q[1 + i] * dq[0] - base.q[j] * dq[k] +
                             base.q[k] * dq[j];
            f[BA_ERR + i] = (plus.ba[i] - minus.ba[i]) / (2 * h);
            f[BG_ERR + i] = (plus.bg[i] - minus.bg[i]) / (2 * h);
        }
        for (unsigned i = 0; i < NERR; ++i)
            for (unsigned j = 0; j <= i; ++j)
                CHECK(fabs((changed.cov[i][j] - base.cov[i][j]) / d - f[i] * f[j]) < 1e-8);
    }
}

static void sustained_rotation(void)
{
    /* The sensor remains level and spins about down for 60 seconds at
     * the maximum admitted rate and time step, with no aiding. */
    EkfState s = initial(0);
    for (unsigned k = 0; k < 6000; ++k) {
        EkfInput z = sample(&s, 0);
        z.core.imu.us = s.now + 10000u;
        z.core.imu.w[2] = 8;
        advance(&s, &z, 0);
    }
    CHECK(fabs(s.q[3] * cos(240.) - s.q[0] * sin(240.)) < 1e-6);
    CHECK(fabs(s.p[2]) < .01 && fabs(s.v[2]) < .001);
    /* For isotropic bias noise the rotating horizontal bias averages
     * out, whereas the vertical bias accumulates coherently. */
    CHECK(s.cov[ROT_ERR][ROT_ERR] < s.cov[ROT_ERR + 2][ROT_ERR + 2]);
    CHECK(s.cov[ROT_ERR + 1][ROT_ERR + 1] < s.cov[ROT_ERR + 2][ROT_ERR + 2]);
}

static void slant_range(void)
{
    EkfState prior = initial(0);
    const double roll = .55;
    prior.terrain = 4;
    prior.p[2] = -2;
    prior.q[0] = cos(.5 * roll);
    prior.q[1] = sin(.5 * roll);
    EkfInput z = sample(&prior, BIT(EKF_RANGE));
    z.core.imu.a[1] = (float)(-gravity * sin(roll));
    z.core.imu.a[2] = (float)(-gravity * cos(roll));
    z.range_m = 6 / cos(roll);
    EkfState s = prior;
    advance(&s, &z, BIT(EKF_RANGE));
    CHECK(s.nis[EKF_RANGE] < 1e-10);
    CHECK(s.cov[EKF_TERRAIN][EKF_TERRAIN] < prior.cov[EKF_TERRAIN][EKF_TERRAIN]);
    CHECK(s.cov[POS_ERR + 2][EKF_TERRAIN] > 0);
    /* A terrain-only update still needs the slant sensitivities to
     * altitude and tilt. Recover the scalar gain from a known perturbation
     * and check the cross covariance using the physical geometry. */
    EkfState predicted = prior;
    z.have_range = false;
    advance(&predicted, &z, 0);
    z.have_range = true;
    s = prior;
    z.range_m += .4;
    advance(&s, &z, BIT(EKF_RANGE));
    unchanged_except(&s, &predicted, EKF_TERRAIN, EKF_TERRAIN + 1);
    CHECK(s.terrain > predicted.terrain);
    const double gain = (s.terrain - predicted.terrain) / .4;
    const double sec = 1 / cos(roll);
    for (unsigned i = 0; i < OT_NAV_DIM; ++i) {
        if (i == EKF_TERRAIN)
            continue;
        const double *p = predicted.cov[i];
        double ph = sec * (p[EKF_TERRAIN] - p[POS_ERR + 2] + 6 * tan(roll) * p[ROT_ERR]);
        CHECK(fabs(s.cov[i][EKF_TERRAIN] - (p[EKF_TERRAIN] - gain * ph)) < 1e-8);
    }
    --z.range_us;
    rejected(&prior, z, EKF_RANGE, EKF_STALE);
    ++z.range_us;
    prior.q[0] = prior.q[1] = sqrt(.5);
    rejected(&prior, z, EKF_RANGE, EKF_INHIBITED);
}

static void magnetic_excitation(void)
{
    EkfState s = initial(0);
    /* At rest, equal and opposite changes on the down axes cancel. */
    s.earth[2] += 1;
    s.body[2] -= 1;
    EkfInput z = sample(&s, OBS_MAG);
    advance(&s, &z, OBS_MAG);
    CHECK(s.nis[EKF_MAG] < 1e-10);
    CHECK(s.cov[EKF_EARTH + 2][EKF_BODY + 2] < 0);

    /* A stationary turntable with independent roll, pitch and yaw.
     * Generate body rates from ZYX Euler kinematics and rotate NED field
     * and gravity directly. No estimator quaternion enters the inputs. */
    const double bias[3] = {1.25, -1.5, .75};
    const double ba[3] = {.06, -.04, .05}, bg[3] = {.003, -.002, .002};
    const double north = 23, down = 42;
    s = initial(0);
    for (unsigned k = 1; k <= 3200; ++k) {
        double t = k * .005, mid = t - .0025;
        double r = .45 * sin(1.1 * mid), p = .35 * sin(.7 * mid);
        double rd = .495 * cos(1.1 * mid), pd = .245 * cos(.7 * mid);
        const double yd = .45;
        unsigned groups = k % 5 == 0 ? OBS_MAG : 0;
        if (k % 20 == 0)
            groups |= OBS_GPS | OBS_BARO;
        z = sample(&s, groups);
        z.core.imu.w[0] = (float)(rd - yd * sin(p) + bg[0]);
        z.core.imu.w[1] = (float)(pd * cos(r) + yd * sin(r) * cos(p) + bg[1]);
        z.core.imu.w[2] = (float)(-pd * sin(r) + yd * cos(r) * cos(p) + bg[2]);
        z.core.imu.a[0] = (float)(gravity * sin(p) + ba[0]);
        z.core.imu.a[1] = (float)(-gravity * sin(r) * cos(p) + ba[1]);
        z.core.imu.a[2] = (float)(-gravity * cos(r) * cos(p) + ba[2]);
        z.core.gps.tow_ms = k * 5;
        r = .45 * sin(1.1 * t);
        p = .35 * sin(.7 * t);
        double x = north * cos(yd * t), y = -north * sin(yd * t);
        double d = x * sin(p) + down * cos(p);
        z.core.mag.ut[0] = (float)(x * cos(p) - down * sin(p) + bias[0]);
        z.core.mag.ut[1] = (float)(y * cos(r) + d * sin(r) + bias[1]);
        z.core.mag.ut[2] = (float)(d * cos(r) - y * sin(r) + bias[2]);
        advance(&s, &z, groups);
    }
    CHECK(s.accepted[EKF_MAG] == 640 && s.accepted[EKF_GNSS] == 160);
    /* Absolute yaw and field azimuth share a degree of freedom here. */
    CHECK(fabs(hypot(s.earth[0], s.earth[1]) - north) < .5);
    CHECK(fabs(s.earth[2] - down) < .5);
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(fabs(s.body[i] - bias[i]) < .5);
        CHECK(fabs(s.ba[i] - ba[i]) < .04);
        CHECK(fabs(s.bg[i] - bg[i]) < .0015);
    }
}

static void airdata(void)
{
    EkfState s = initial(0);
    s.v[0] = 20;
    EkfInput z = sample(&s, OBS_GPS | BIT(EKF_PITOT));
    z.core.gps.vel_mm_s[0] = 20000;
#if OT_NAV_DIM == 22
    rejected(&s, z, EKF_PITOT, EKF_UNSUPPORTED);
#else
    /* GNSS during this tick, a missing fix, an expired fix and low speed. */
    EkfState flying = s;
    advance(&flying, &z, OBS_GPS | BIT(EKF_PITOT));
    z = sample(&s, BIT(EKF_PITOT));
    rejected(&s, z, EKF_PITOT, EKF_INHIBITED);
    s = initial(0);
    z = sample(&s, OBS_GPS | BIT(EKF_PITOT));
    rejected(&s, z, EKF_PITOT, EKF_INHIBITED);
    s = flying;
    z = sample(&s, BIT(EKF_PITOT));
    z.rho = NAN;
    rejected(&s, z, EKF_PITOT, EKF_INVALID);
    z.rho = 1.2;
    --z.pitot.us;
    rejected(&s, z, EKF_PITOT, EKF_STALE);
    ++z.pitot.us;
    z.pitot.pa = 4;
    rejected(&s, z, EKF_PITOT, EKF_INHIBITED);
    z.pitot.pa = 1000;
    rejected(&s, z, EKF_PITOT, EKF_OUTLIER);
    for (unsigned k = 0; k < 59; ++k) {
        z = sample(&s, 0);
        advance(&s, &z, 0);
    }
    z = sample(&s, BIT(EKF_PITOT));
    advance(&s, &z, BIT(EKF_PITOT));
    CHECK(s.gnss_age_us == 300000);
    rejected(&s, sample(&s, BIT(EKF_PITOT)), EKF_PITOT, EKF_INHIBITED);
    /* More than one full counter period without GNSS cannot revive it. */
    s.gnss_age_us = UINT32_MAX - 1u;
    rejected(&s, sample(&s, BIT(EKF_PITOT)), EKF_PITOT, EKF_INHIBITED);

    /* Pure lateral motion relative to the probe changes neither the
     * axial pressure nor the information about crosswind at this heading. */
    s = flying;
    s.v[1] = 5;
    z = sample(&s, BIT(EKF_PITOT));
    z.rho = 1;
    z.pitot.pa = 200;
    EkfState predicted = s;
    EkfInput imu = sample(&s, 0);
    advance(&predicted, &imu, 0);
    advance(&s, &z, BIT(EKF_PITOT));
    CHECK(s.nis[EKF_PITOT] < 1e-8);
    CHECK(s.cov[EKF_WIND][EKF_WIND] < predicted.cov[EKF_WIND][EKF_WIND]);
    CHECK(fabs(s.cov[EKF_WIND + 1][EKF_WIND + 1] - predicted.cov[EKF_WIND + 1][EKF_WIND + 1]) <
          1e-10);
    s = flying;
    s.v[1] = 5;
    z.pitot.pa += 6;
    advance(&s, &z, BIT(EKF_PITOT));
    unchanged_except(&s, &predicted, EKF_WIND, EKF_WIND + 2);
    CHECK(s.wind[0] < predicted.wind[0] && fabs(s.wind[1] - predicted.wind[1]) < 1e-9);
    CHECK(s.cov[VEL_ERR][EKF_WIND] > predicted.cov[VEL_ERR][EKF_WIND]);
    CHECK(s.cov[ROT_ERR + 2][EKF_WIND] > predicted.cov[ROT_ERR + 2][EKF_WIND]);

    /* Circular trajectory relative to the air mass, drifting with a
     * constant NED wind. The changing heading excites both wind axes. */
    const double wn = 2, we = -1.5, metres_e7 = .011131949;
    s = initial(0);
    s.v[0] = 20 + wn;
    s.v[1] = we;
    for (unsigned k = 1; k <= 2400; ++k) {
        double t = .005 * k, c = cos(.5 * t), sn = sin(.5 * t);
        unsigned groups = k % 10 == 0 ? OBS_MAG | BIT(EKF_PITOT) : 0;
        if (k % 20 == 0 || k == 1)
            groups |= OBS_GPS;
        z = sample(&s, groups);
        z.core.imu.w[2] = .5f;
        z.core.imu.a[1] = 10;
        z.core.mag.ut[0] = (float)(22 * c);
        z.core.mag.ut[1] = (float)(-22 * sn);
        z.core.gps.tow_ms = k * 5;
        z.core.gps.vel_mm_s[0] = (int32_t)lround(1000 * (20 * c + wn));
        z.core.gps.vel_mm_s[1] = (int32_t)lround(1000 * (20 * sn + we));
        z.core.gps.lat_e7 += (int32_t)lround((40 * sn + wn * t) / metres_e7);
        z.core.gps.lon_e7 += (int32_t)lround((40 * (1 - c) + we * t) / (metres_e7 * home.cos_lat));
        advance(&s, &z, groups);
    }
    CHECK(s.accepted[EKF_PITOT] == 240);
    CHECK(hypot(s.wind[0] - wn, s.wind[1] - we) < .5);
#endif
}

int main(void)
{
    clocks_and_faults();
    group_gating();
    vertical_observations();
    inertial();
    prediction_derivative();
    sustained_rotation();
    slant_range();
    magnetic_excitation();
    airdata();
    printf("ESKF%d C ABI synthetic tests passed\n", OT_NAV_DIM);
    return EXIT_SUCCESS;
}
