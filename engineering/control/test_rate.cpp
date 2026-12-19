/* SPDX-License-Identifier: GPL-3.0-or-later
 * C++20 rate loop through its C interface, with independent sign and limit checks. */
#include "rate.h"
#include "flight11.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error "Rate checks require assert"
#endif

static const double kp[] = {8., 8., 1.8}, zero[] = {0., 0., 0.};

static void reject(OtRate *s, const double cmd[3], const double w[3], const double gain[3])
{
    OtRate before;
    memcpy(&before, s, sizeof before);
    double out[3] = {31., 32., 33.};
    assert(!ot_rate_step(s, s->mode, cmd, w, gain, out));
    assert(!memcmp(&before, s, sizeof before));
    assert(out[0] == 31. && out[1] == 32. && out[2] == 33.);
}

static void reject_limited(OtRate *s, const double loss[3], unsigned negative, unsigned positive)
{
    OtRate before;
    memcpy(&before, s, sizeof before);
    assert(!ot_rate_feedback_limited(s, loss, negative, positive));
    assert(!memcmp(&before, s, sizeof before));
}

static void reject_feedback(OtRate *s, const double loss[3])
{
    OtRate before;
    memcpy(&before, s, sizeof before);
    assert(!ot_rate_feedback(s, loss));
    assert(!memcmp(&before, s, sizeof before));
    reject_limited(s, loss, 2u, 5u);
}

static void failures(void)
{
    OtRate s = {};
    double out[3];
    reject_feedback(&s, zero);
    assert(!ot_rate_feedback_limited(NULL, zero, 7u, 7u));
    assert(!ot_rate_step(&s, 3, zero, zero, kp, out));
    assert(!ot_rate_step(NULL, OT_HOVER_RATE, zero, zero, kp, out));
    assert(!ot_rate_step(&s, OT_HOVER_RATE, zero, zero, kp, NULL));
    reject(&s, NULL, zero, kp);
    reject(&s, zero, NULL, kp);
    reject(&s, zero, zero, NULL);
    assert(ot_rate_step(&s, OT_HOVER_RATE, zero, zero, kp, out));
    reject_feedback(&s, NULL);
    for (unsigned i = 0; i < 3; ++i) {
        double bad[3] = {1., 1., 1.};
        bad[i] = NAN;
        reject(&s, bad, zero, kp);
        reject(&s, zero, bad, kp);
        reject(&s, zero, zero, bad);
        reject_feedback(&s, bad);
        bad[i] = INFINITY;
        reject(&s, zero, bad, kp);
        bad[i] = 0.;
        reject(&s, zero, zero, bad);
        bad[i] = 2.1;
        reject(&s, zero, bad, kp);
        OtRate copy = s;
        copy.filtered_accel[i] = NAN;
        reject(&copy, zero, zero, kp);
        copy = s;
        copy.integral[i] = 1.;
        reject(&copy, zero, zero, kp);
    }
}

/* Start with nonzero state and a provisional allocation. A bad last axis
 * must roll back even the valid axes that preceded it. */
static void input_limits(unsigned mode)
{
    OtRate s = {};
    const double demand[] = {.04, -.03, .012}, loss[] = {.1, -.1, -.1};
    const double high[] = {20., 20., 20.};
    double out[3];
    assert(ot_rate_step(&s, mode, demand, zero, kp, out));
    assert(ot_rate_feedback(&s, loss) && s.blocked == 3u && s.integral[2] > 0.);
    for (unsigned i = 0; i < 3; ++i) {
        double bad[3] = {.02, .02, .02};
        for (int sign = -1; sign <= 1; sign += 2) {
            bad[i] = sign * nextafter(4., INFINITY);
            reject(&s, bad, demand, kp);
            bad[i] = sign * nextafter(2., INFINITY);
            reject(&s, demand, bad, kp);
            bad[i] = sign * nextafter(500., INFINITY);
            reject_feedback(&s, bad);
            bad[i] = copysign(INFINITY, sign);
            reject(&s, bad, demand, kp);
            reject(&s, demand, bad, kp);
            reject(&s, demand, zero, bad);
            reject_feedback(&s, bad);
        }
        bad[i] = nextafter(20., INFINITY);
        reject(&s, demand, zero, bad);
    }
    s = OtRate{};
    for (int sign = -1; sign <= 1; sign += 2) {
        double cmd[] = {4. * sign, -4. * sign, 4. * sign};
        double gyro[] = {-2. * sign, 2. * sign, -2. * sign};
        const double edge[] = {500. * sign, -500. * sign, 500. * sign};
        assert(ot_rate_step(&s, mode, cmd, gyro, high, out));
        assert(ot_rate_feedback(&s, edge));
        for (unsigned j = 0; j < 3; ++j) {
            const double limit = j == 2 ? .4 : .9;
            assert(isfinite(out[j]) && fabs(s.target[j]) <= limit);
            if (sign < 0) {
                assert(s.target[j] == copysign(limit, cmd[j]));
                assert(s.d[j] == 0. && s.integral[j] == 0.);
                assert(fabs(out[j] - 20. * (s.target[j] - gyro[j]) - s.ff[j]) < 1.e-13);
            } else {
                assert(s.d[j] * gyro[j] < 0. && fabs(s.d[j]) < 60.);
                assert(fabs(fabs(s.target[j]) - (limit - (j == 2 ? .01 : .03))) < 1.e-14);
            }
        }
    }
}

static void derivative(void)
{
    OtRate s = {};
    double cmd[] = {.8, -.8, .32}, w[] = {.2, -.1, .05}, out[3];
    ot_rate_frame(&s, UINT32_MAX - 1u);
    assert(ot_rate_step(&s, OT_HOVER_RATE, zero, w, kp, out));
    for (unsigned i = 0; i < 3; ++i)
        assert(s.d[i] == 0.);
    ot_rate_frame(&s, UINT32_MAX);
    assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, w, kp, out));
    for (unsigned i = 0; i < 3; ++i) {
        assert(s.d[i] == 0. && fabs(s.target[i]) <= (i == 2 ? .01 : .03));
        assert(s.ff[i] * cmd[i] > 0. && fabs(s.p[i] - kp[i] * (s.target[i] - w[i])) < 1.e-14);
        assert(fabs(out[i] - (s.p[i] + s.prior_i[i] + s.ff[i])) < 1.e-14);
    }
    ot_rate_frame(&s, 0u);
    w[0] += .05;
    assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, w, kp, out));
    assert(s.d[0] < 0. && s.d[1] == 0. && s.d[2] == 0.);
    assert(!ot_rate_step(&s, OT_CONVERSION_RATE, cmd, w, kp, out));
    double first = s.d[0];
    ot_rate_frame(&s, 1u);
    assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, w, kp, out) && s.d[0] < first);
    double z = 6.283185307179586 * 12. * .005;
    assert(fabs(first + .075 * 10. * pow(z / (1. + z), 2.)) < 1.e-13);
    OtRate damped = s;
    for (unsigned i = 0; i < 100; ++i)
        assert(ot_rate_step(&damped, OT_HOVER_RATE, cmd, w, kp, out));
    assert(fabs(damped.d[0]) < 1.e-12);
    ot_rate_frame(&s, 14u);
    assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, zero, kp, out));
    for (unsigned i = 0; i < 3; ++i)
        assert(s.d[i] == 0.);
    double last = s.target[0];
    ot_rate_frame(&s, 16u);
    cmd[0] = -.9;
    assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, zero, kp, out));
    assert(fabs(s.target[0] - (last - .03)) < 1.e-14 && s.d[0] == 0.);
    double stored = s.integral[0];
    assert(fabs(stored) > 1.e-7);
    ot_rate_frame(&s, 816u);
    assert(!ot_rate_feedback(&s, zero));
    assert(ot_rate_step(&s, OT_HOVER_RATE, zero, zero, kp, out));
    assert(fabs(s.prior_i[0] - stored * pow(1. - .005, 800.)) < 1.e-14);
}

static void stale_frame(OtRate *s, uint32_t frame)
{
    OtRate before;
    memcpy(&before, s, sizeof before);
    ot_rate_frame(s, frame);
    assert(!memcmp(&before, s, sizeof before));
}

static void interrupted(unsigned mode)
{
    OtRate s = {};
    const double cmd[] = {.05, -.05, .02}, w[] = {.01, -.01, .005};
    const double reverse[] = {-4., 4., -4.}, fresh[] = {-.19, .13, -.07};
    const double bad[] = {0., 0., NAN};
    double out[3];
    ot_rate_frame(&s, UINT32_MAX - 2u);
    assert(ot_rate_step(&s, mode, cmd, zero, kp, out));
    ot_rate_frame(&s, UINT32_MAX - 1u);
    assert(ot_rate_step(&s, mode, cmd, w, kp, out));
    for (unsigned i = 0; i < 3; ++i)
        assert(s.integral[i] != 0. && s.d[i] * w[i] < 0.);
    stale_frame(&s, s.frame);
    stale_frame(&s, s.frame - 1u);
    stale_frame(&s, s.frame + UINT32_C(0x80000000));
    const OtRate last = s;
    /* Miss MAX, 0 and 1. Do not differentiate across the interruption,
     * and do not apply the missing samples again on a failed retry. */
    ot_rate_frame(&s, 2u);
    assert(s.reseed && s.frame == 2u);
    reject_feedback(&s, zero);
    reject(&s, reverse, bad, kp);
    stale_frame(&s, 2u);
    stale_frame(&s, UINT32_MAX);
    assert(ot_rate_step(&s, mode, reverse, fresh, kp, out) && !s.reseed);
    for (unsigned i = 0; i < 3; ++i) {
        double seconds = mode == OT_CONVERSION_RATE ? 4. : (i == 2 ? 2. : 1.);
        assert(fabs(s.prior_i[i] - last.integral[i] * pow(1. - .005 / seconds, 4.)) < 1.e-15);
        assert(s.omega[i] == fresh[i] && s.filtered_accel[i] == 0. && s.d[i] == 0.);
        double delta = copysign(i == 2 ? .01 : .03, reverse[i]);
        assert(fabs(s.target[i] - last.target[i] - delta) < 1.e-14);
    }
    ot_rate_frame(&s, 3u);
    assert(ot_rate_step(&s, mode, reverse, zero, kp, out));
    for (unsigned i = 0; i < 3; ++i)
        assert(s.d[i] * fresh[i] > 0.);
    ot_rate_frame(&s, 32005u);
    assert(s.reseed && ot_rate_step(&s, mode, cmd, zero, kp, out));
    for (unsigned i = 0; i < 3; ++i)
        assert(s.prior_i[i] == 0. && s.d[i] == 0.);
}

static void saturation(unsigned axis, double sign)
{
    OtRate s = {};
    double cmd[3] = {}, loss[3] = {}, out[3];
    cmd[axis] = .09 * sign;
    loss[axis] = .2 * sign;
    for (unsigned k = 0; k < 500; ++k) {
        assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, zero, kp, out));
        assert(s.free_i[axis] * sign > 0.);
        assert(ot_rate_feedback(&s, loss));
        assert(s.blocked == (1u << axis));
        for (unsigned j = 0; j < 3; ++j)
            assert(s.integral[j] == 0.);
    }
    assert(ot_rate_feedback(&s, zero) && !s.blocked);
    double once = s.integral[axis];
    assert(once * sign > 0. && ot_rate_feedback(&s, zero) && s.integral[axis] == once);
    loss[axis] *= -1.;
    for (unsigned k = 0; k < 2000; ++k) {
        assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, zero, kp, out) && ot_rate_feedback(&s, loss));
        assert(!s.blocked);
    }
    double cap = axis == 2 ? .04 : .18;
    assert(fabs(s.integral[axis] - sign * cap) < 1.e-14);
    cmd[axis] *= -1.;
    for (unsigned k = 0; k < 1000; ++k)
        assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, zero, kp, out) && ot_rate_feedback(&s, loss));
    assert(s.blocked == (1u << axis) && s.integral[axis] == 0.);
    assert(ot_rate_step(&s, OT_HOVER_RATE, cmd, zero, kp, out) && s.integral[axis] * sign < 0.);
    /* An extreme measured rotation must not wind up any axis. */
    s = OtRate{};
    cmd[axis] = 2. * sign;
    for (unsigned k = 0; k < 300; ++k)
        assert(ot_rate_step(&s, OT_HOVER_RATE, zero, cmd, kp, out) && s.integral[axis] == 0.);
}

/* The clipping direction can differ per axis and change between the
 * provisional limiter and actual allocation of the same output. */
static void mixed_feedback(void)
{
    OtRate s = {};
    const double trim[] = {.004, -.004, .002}, small[] = {-.001, .001, -.0005};
    const double reverse[] = {-.008, .008, -.005};
    const double band[] = {.0001, -.0001, .00001};
    const double drive[] = {.2, -.3, .1}, brake[] = {-.2, .3, -.1};
    double out[3];
    assert(ot_rate_step(&s, OT_CONVERSION_RATE, trim, zero, kp, out));
    assert(ot_rate_feedback(&s, band) && !s.blocked);
    for (unsigned i = 0; i < 3; ++i) {
        double loss[3] = {band[0], band[1], band[2]};
        loss[i] = nextafter(band[i], drive[i]);
        assert(ot_rate_feedback(&s, loss) && s.blocked == (1u << i));
        for (unsigned j = 0; j < 3; ++j)
            assert(s.integral[j] == (i == j ? 0. : s.free_i[j]));
    }
    assert(ot_rate_feedback(&s, drive) && s.blocked == 7u);
    assert(ot_rate_feedback(&s, brake) && !s.blocked);
    /* A small reversal must unwind the stored trim even while clipped. */
    assert(ot_rate_step(&s, OT_CONVERSION_RATE, small, zero, kp, out));
    assert(ot_rate_feedback(&s, brake) && !s.blocked);
    for (unsigned i = 0; i < 3; ++i) {
        assert(s.integral[i] * trim[i] > 0. && fabs(s.integral[i]) < fabs(s.prior_i[i]));
        assert(fabs(out[i] - s.p[i] - s.ff[i] - s.prior_i[i]) < 1.e-15);
    }
    /* The larger reversal would cross zero. Clip only that overshoot,
     * then permit negative and positive integration on release. */
    assert(ot_rate_step(&s, OT_CONVERSION_RATE, reverse, zero, kp, out));
    assert(ot_rate_feedback(&s, brake) && s.blocked == 7u);
    for (unsigned i = 0; i < 3; ++i)
        assert(s.integral[i] == 0. && s.free_i[i] * reverse[i] > 0.);
    assert(ot_rate_step(&s, OT_CONVERSION_RATE, reverse, zero, kp, out));
    assert(ot_rate_feedback(&s, zero) && !s.blocked);
    for (unsigned i = 0; i < 3; ++i)
        assert(s.prior_i[i] == 0. && s.integral[i] * reverse[i] > 0.);
}

/* Exercise all 64 combinations on the same two fixed samples. Roll and
 * yaw request positive trim, pitch negative. Replacing a decision must
 * always start from the original prior and free candidates. */
static void directional_feedback(unsigned mode)
{
    OtRate s = {};
    const double command[] = {.04, -.03, .012};
    double out[3];
    assert(ot_rate_step(&s, mode, command, zero, kp, out));
    assert(ot_rate_step(&s, mode, command, zero, kp, out));
    const OtRate sample = s;
    for (unsigned i = 0; i < 3; ++i) {
        assert(sample.prior_i[i] * command[i] > 0.);
        assert((sample.free_i[i] - sample.prior_i[i]) * command[i] > 0.);
    }
    for (unsigned negative = 0u; negative < 8u; ++negative) {
        for (unsigned positive = 0u; positive < 8u; ++positive) {
            assert(ot_rate_feedback_limited(&s, zero, negative, positive));
            const unsigned expected = (negative & 2u) | (positive & 5u);
            assert(s.blocked == expected);
            for (unsigned i = 0; i < 3; ++i) {
                assert(s.shortfall[i] == 0.);
                assert(s.prior_i[i] == sample.prior_i[i] && s.free_i[i] == sample.free_i[i]);
                const bool held = (expected & (1u << i)) != 0u;
                assert(s.integral[i] == (held ? sample.prior_i[i] : sample.free_i[i]));
            }
        }
    }

    /* Pitch lacks negative moment. Roll has a negative residual too,
     * but the independent reserve guard can block its positive update. */
    const double loss[] = {-.2, -.3, -.1};
    assert(ot_rate_feedback_limited(&s, loss, 0u, 1u) && s.blocked == 3u);
    assert(!memcmp(s.shortfall, loss, sizeof loss));
    assert(ot_rate_feedback_limited(&s, loss, 1u, 2u) && s.blocked == 2u);
    assert(!memcmp(s.shortfall, loss, sizeof loss));
    reject_limited(&s, zero, 8u, 0u);
    reject_limited(&s, zero, 7u, 8u);
    reject_limited(&s, zero, ~0u, 7u);
    reject_limited(&s, zero, 0u, 1u << 15);
    OtRate bad = s;
    bad.free_i[2] = NAN;
    reject_limited(&bad, zero, 7u, 7u);

    /* Legacy feedback replaces both the shortfall and the masks. */
    assert(ot_rate_feedback(&s, zero) && !s.blocked);
    assert(!memcmp(s.integral, sample.free_i, sizeof s.integral));
    assert(ot_rate_feedback_limited(&s, zero, 0u, 0u) && !s.blocked);
    assert(!memcmp(s.integral, sample.free_i, sizeof s.integral));
}

static void directional_unwind(double sign)
{
    OtRate s = {};
    s.primed = 1u;
    const unsigned negative = sign < 0. ? 7u : 0u;
    const unsigned positive = sign > 0. ? 7u : 0u;
    const double opposite[] = {-.1 * sign, -.2 * sign, -.3 * sign};
    // 同方向更新，三种不同情况。退回一部分、越零、继续加深。
    s.prior_i[0] = -.001 * sign;
    s.free_i[0] = -.0005 * sign;
    s.prior_i[1] = -.0001 * sign;
    s.free_i[1] = .0001 * sign;
    s.prior_i[2] = .001 * sign;
    s.free_i[2] = .0011 * sign;
    assert(ot_rate_feedback_limited(&s, opposite, negative, positive));
    assert(!memcmp(s.shortfall, opposite, sizeof opposite));
    assert(s.blocked == 6u && s.integral[0] == s.free_i[0]);
    assert(s.integral[1] == 0. && s.integral[2] == s.prior_i[2]);
    assert(ot_rate_feedback_limited(&s, zero, 7u, 7u));
    assert(s.blocked == 6u && s.integral[0] == s.free_i[0]);
    assert(s.integral[1] == 0. && s.integral[2] == s.prior_i[2]);
    assert(ot_rate_feedback_limited(&s, opposite, positive, negative));
    assert(!s.blocked && !memcmp(s.integral, s.free_i, sizeof s.integral));

    /* An exact return to zero is allowed and must not flag clipping. */
    s.free_i[1] = 0.;
    assert(ot_rate_feedback_limited(&s, zero, 7u, 7u));
    assert(s.blocked == 4u && s.integral[1] == 0.);
}

/* Closed-form impulse response for the gyro and derivative low-pass
 * filters in series. Equal poles need the repeated-root expression. */
static double impulse(unsigned lag, double gyro, double accel)
{
    const double a = 1. - gyro, b = 1. - accel, n = lag + 1.;
    if (a == b)
        return gyro * accel * n * pow(a, lag);
    return gyro * accel * (pow(a, n) - pow(b, n)) / (a - b);
}

static void held_out_gyro(unsigned mode)
{
    /* Fixed synthetic gyro samples in mrad/s at 200 Hz. Independent of
     * the moment disturbances and of any plant or actuator response. */
    static const int w[][3] = {{0, 0, 0},     {17, -8, 9},   {-13, 11, -4}, {19, -16, 6},
                               {-22, 21, -8}, {11, -13, 5},  {-16, 17, -7}, {18, -21, 8},
                               {-14, 9, -2},  {25, -11, 11}, {-9, 16, -7},  {15, -23, 4},
                               {-17, 18, -5}, {10, -19, 2},  {-21, 11, -3}, {12, -16, 9},
                               {-23, 6, -8},  {14, -13, 6},  {-19, 18, -9}, {0, 0, 0}};
    const double dt = .005, kd[] = {.075, .075, .030}, z = 6.283185307179586 * dt;
    const double gyro = mode == OT_HOVER_RATE ? 12. * z / (1. + 12. * z) : 1.;
    const double plus[] = {.17, -.11, .06}, minus[] = {-.12, .19, -.09};
    OtRate quiet = {}, switched = {};
    double raw[3] = {}, filtered[3] = {}, out[3], other[3];
    for (unsigned k = 0; k < sizeof w / sizeof *w; ++k) {
        double sample[3];
        for (unsigned i = 0; i < 3; ++i)
            sample[i] = .001 * w[k][i];
        const double *cmd = (k / 4u) % 2u ? plus : minus;
        assert(ot_rate_step(&quiet, mode, zero, sample, kp, out));
        assert(ot_rate_step(&switched, mode, cmd, sample, kp, other));
        for (unsigned i = 0; i < 3; ++i) {
            double pole = (i == 2 ? 8. : 12.) * z;
            double expected = 0.;
            for (unsigned j = 1; j <= k; ++j)
                expected +=
                    .001 * (w[j][i] - w[j - 1][i]) * impulse(k - j, gyro, pole / (1. + pole)) / dt;
            assert(fabs(quiet.d[i] + kd[i] * expected) < 1.e-13);
            assert(quiet.d[i] == switched.d[i] && quiet.omega[i] == switched.omega[i]);
            assert(fabs(other[i] - switched.p[i] - switched.d[i] - switched.prior_i[i] -
                        switched.ff[i]) < 1.e-14);
            if (k) {
                double slope = .001 * (w[k][i] - w[k - 1][i]) / dt;
                raw[i] += slope * slope;
                filtered[i] += quiet.filtered_accel[i] * quiet.filtered_accel[i];
            }
        }
    }
    for (unsigned i = 0; i < 3; ++i)
        assert(filtered[i] < .10 * raw[i]);
    for (unsigned k = 0; k < 128; ++k)
        assert(ot_rate_step(&quiet, mode, zero, zero, kp, out));
    for (unsigned i = 0; i < 3; ++i)
        assert(fabs(quiet.d[i]) < 1.e-12 && fabs(out[i] - quiet.prior_i[i]) < 1.e-12);
}

static void local_limits(void)
{
    C10Estimate e = {.q = {1., 0., 0., 0.}, .omega = {-.1, .1, -.09}};
    C10Target t = {};
    C10State s;
    c10_reset(&s);
    double d[4];
    assert(c10_step(&s, &e, &t, false, d));
    assert(d[1] == 650. && d[2] == -650. && d[3] == 40.);
    /* Braking at 0.09 rad/s already inhibits yaw I before clipping.
     * At a smaller yaw rate the separate limit path must block it. */
    assert(s.rate.blocked == 3u && s.rate.free_i[2] == 0.);
    for (unsigned j = 0; j < 3; ++j)
        assert(s.rate.integral[j] == 0.);
    c10_reset(&s);
    e.omega[2] = -.02;
    assert(c10_step(&s, &e, &t, false, d));
    assert(s.rate.free_i[2] > 0. && s.rate.blocked == 7u && s.rate.integral[2] == 0.);
    e.omega[2] = -.09;
    /* Force a deficit on every moment axis with all virtual stations
     * unavailable and no dynamic pressure at the surfaces. */
    F11Sense m = {.nav = e, .density = 1.225, .mass = 2400., .unavailable = 63u};
    F11Target ref = {};
    F11Law law = {};
    F11Action y;
    const double inertia[] = {4800., 6200., 8700.};
    assert(f11_control(&law, &m, &ref, &y) && f11_recheck(&m, &y));
    assert(y.limited == 15u && law.rate.blocked == 7u);
    for (unsigned i = 0; i < 3; ++i) {
        assert(law.rate.integral[i] == 0.);
        assert(fabs(law.rate.shortfall[i] * inertia[i] - y.demand[i + 1]) < 1.e-9);
    }
}

int main(void)
{
    failures();
    derivative();
    for (unsigned mode = OT_HOVER_RATE; mode <= OT_CONVERSION_RATE; ++mode) {
        input_limits(mode);
        directional_feedback(mode);
        interrupted(mode);
        held_out_gyro(mode);
    }
    mixed_feedback();
    directional_unwind(1.);
    directional_unwind(-1.);
    for (unsigned i = 0; i < 3; ++i) {
        saturation(i, 1.);
        saturation(i, -1.);
    }
    local_limits();
    puts("Rate loop checks passed");
    return 0;
}
