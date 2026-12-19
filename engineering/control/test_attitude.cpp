/* SPDX-License-Identifier: GPL-3.0-or-later
 * Geometric attitude checks using individual rotations, q / -q pairs
 * and an Euler-rate identity that is independent of the implementation. */
#include "wing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const double pi = 3.14159265358979323846;
static void near(double actual, double expected)
{
    if (!(fabs(actual - expected) < 1.e-11))
        fprintf(stderr, "attitude got %.17g, expected %.17g\n", actual, expected);
    assert(fabs(actual - expected) < 1.e-11);
}
static void body(OtAttitudeInput *x, double roll, double pitch, double yaw)
{
    double a = roll / 2., b = pitch / 2., c = yaw / 2.;
    x->q[0] = cos(a) * cos(b) * cos(c) + sin(a) * sin(b) * sin(c);
    x->q[1] = sin(a) * cos(b) * cos(c) - cos(a) * sin(b) * sin(c);
    x->q[2] = cos(a) * sin(b) * cos(c) + sin(a) * cos(b) * sin(c);
    x->q[3] = cos(a) * cos(b) * sin(c) - sin(a) * sin(b) * cos(c);
}

static void normal_and_twist(void)
{
    OtAttitudeInput x = {.q = {1.}, .heading_gain = .8};
    OtAttitude y;
    assert(ot_attitude(&x, &y));
    for (unsigned j = 0; j < 3; ++j)
        near(y.body_rate[j], 0.);
    for (int direction = -1; direction <= 1; direction += 2) {
        x.roll = direction * .1;
        x.pitch = x.yaw = 0.;
        assert(ot_attitude(&x, &y));
        near(y.tilt_error[0], x.roll);
        near(y.body_rate[0], 3.6 * x.roll);
        near(y.heading_error, 0.);
        x.pitch = x.roll;
        x.roll = 0.;
        assert(ot_attitude(&x, &y));
        near(y.tilt_error[1], x.pitch);
        near(y.body_rate[1], 3.6 * x.pitch);
        x.pitch = 0.;
        x.yaw = direction * .1;
        assert(ot_attitude(&x, &y));
        near(y.body_rate[2], .8 * x.yaw);
        x.roll = .40;
        assert(ot_attitude(&x, &y));
        near(y.heading_weight, .15);
        near(y.heading_error, x.yaw);
        near(y.body_rate[2], .15 * .8 * x.yaw);
        assert(y.body_rate[0] == .90);
        x.roll = 0.;
        x.yaw = direction * (pi - .01);
        body(&x, 0., 0., -x.yaw);
        assert(ot_attitude(&x, &y));
        near(y.heading_error, -direction * .02);
        body(&x, 0., 0., 0.);
    }
}
static void equivalent_and_feedforward(void)
{
    OtAttitudeInput x = {
        .roll = .23, .pitch = -.18, .yaw = 1.6, .yaw_rate = -.06, .heading_gain = 1.2};
    body(&x, x.roll, x.pitch, x.yaw);
    OtAttitude y, z;
    assert(ot_attitude(&x, &y));
    near(y.body_rate[0], -x.yaw_rate * sin(x.pitch));
    near(y.body_rate[1], x.yaw_rate * cos(x.pitch) * sin(x.roll));
    near(y.body_rate[2], x.yaw_rate * cos(x.pitch) * cos(x.roll));
    near(y.heading_error, 0.);
    x.pitch = .13;
    x.roll = .18;
    x.yaw = -2.97;
    assert(ot_attitude(&x, &y));
    for (unsigned j = 0; j < 4; ++j)
        x.q[j] *= -1.;
    assert(ot_attitude(&x, &z));
    near(y.heading_error, z.heading_error);
    near(y.heading_weight, z.heading_weight);
    for (unsigned j = 0; j < 3; ++j)
        near(y.body_rate[j], z.body_rate[j]);
    body(&x, 0., 0., 0.);
    x.yaw = pi;
    x.roll = x.pitch = 0.;
    assert(ot_attitude(&x, &y));
    near(y.heading_error, pi);
}
/* Independent 3x3 reconstruction, no quaternion operations. The
 * requested rotation must equal the measured attitude times the finite
 * normal-axis alignment times the heading twist, in that order. */
static void rotation(double roll, double pitch, double yaw, double r[3][3])
{
    double a = sin(roll), b = cos(roll), c = sin(pitch), d = cos(pitch), e = sin(yaw), f = cos(yaw);
    r[0][0] = d * f;
    r[0][1] = a * c * f - b * e;
    r[0][2] = b * c * f + a * e;
    r[1][0] = d * e;
    r[1][1] = a * c * e + b * f;
    r[1][2] = b * c * e - a * f;
    r[2][0] = -c;
    r[2][1] = a * d;
    r[2][2] = b * d;
}

static void aligned_rates(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        OtAttitudeInput x = {.roll = sign * .44,
                             .pitch = -sign * .44,
                             .yaw = sign * pi,
                             .yaw_rate = -sign * .12,
                             .heading_gain = 1.,
                             .roll_rate = sign * .30,
                             .pitch_rate = .32};
        body(&x, x.roll, x.pitch, x.yaw);
        OtAttitude y{};
        assert(ot_attitude(&x, &y));
        // Euler ZYX derivatives at the desired orientation, in FRD axes.
        const double turn = x.yaw_rate * cos(x.pitch);
        const double expected[] = {x.roll_rate - x.yaw_rate * sin(x.pitch),
                                   x.pitch_rate * cos(x.roll) + turn * sin(x.roll),
                                   -x.pitch_rate * sin(x.roll) + turn * cos(x.roll)};
        for (unsigned i = 0; i < 3; ++i) {
            near(y.feedforward[i], expected[i]);
            near(y.body_rate[i], expected[i]);
        }

        // 航向转过 90 度时，俯仰轴在水平测量机体系中指向负 X。
        // The target bank and pitch must not rotate that horizontal axis.
        body(&x, 0., 0., 0.);
        x.yaw = pi / 2.;
        x.roll_rate = x.yaw_rate = 0.;
        x.pitch_rate = sign * .32;
        assert(ot_attitude(&x, &y));
        near(y.feedforward[0], -x.pitch_rate);
        near(y.feedforward[1], 0.);
        near(y.feedforward[2], 0.);
    }
}

/* Differentiate the desired rotation matrix at fixed measured attitude.
 * Rdot R^T gives angular velocity in NED. Rotate that vector into the
 * measured body, independently of the quaternion feed-forward axes. */
static void derivative_check(const OtAttitudeInput& x, const double pose[3], const OtAttitude& y)
{
    constexpr double h = .001;
    const double times[4] = {-2. * h, -h, h, 2. * h};
    double sample[4][3][3], desired[3][3], measured[3][3], skew[3][3]{};
    rotation(x.roll, x.pitch, x.yaw, desired);
    rotation(pose[0], pose[1], pose[2], measured);
    for (unsigned k = 0; k < 4; ++k) {
        const double t = times[k];
        const double yaw = remainder(x.yaw + t * x.yaw_rate, 2. * pi);
        rotation(x.roll + t * x.roll_rate, x.pitch + t * x.pitch_rate, yaw, sample[k]);
    }
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned j = 0; j < 3; ++j) {
            const double rate =
                (sample[0][i][j] - sample[3][i][j] + 8. * (sample[2][i][j] - sample[1][i][j])) /
                (12. * h);
            for (unsigned k = 0; k < 3; ++k)
                skew[i][k] += rate * desired[k][j];
        }
    }
    const double ned[] = {.5 * (skew[2][1] - skew[1][2]), .5 * (skew[0][2] - skew[2][0]),
                          .5 * (skew[1][0] - skew[0][1])};
    for (unsigned i = 0; i < 3; ++i) {
        double projected = 0.;
        for (unsigned k = 0; k < 3; ++k)
            projected += measured[k][i] * ned[k];
        near(y.feedforward[i], projected);
        const double feedback =
            i < 2 ? 3.6 * y.tilt_error[i] : y.heading_weight * x.heading_gain * y.heading_error;
        const double limit = i < 2 ? .90 : .40;
        near(y.body_rate[i], fmax(-limit, fmin(limit, feedback + projected)));
        assert(fabs(y.body_rate[i]) <= limit);
    }
}

static void misaligned_rates(void)
{
    const double poses[][3] = {{.67, -.32, 2.17}, {-.62, .25, -2.86}, {.11, -.05, .18}};
    for (int sign = -1; sign <= 1; sign += 2) {
        // Both the positive and negative central differences cross the yaw seam.
        OtAttitudeInput x = {.roll = -.42 * sign,
                             .pitch = .39 * sign,
                             .yaw = sign * (pi - .00004),
                             .yaw_rate = .11 * sign,
                             .heading_gain = 1.6,
                             .roll_rate = -.29 * sign,
                             .pitch_rate = .31 * sign};
        for (const auto& pose : poses) {
            body(&x, pose[0], pose[1], pose[2]);
            for (double& value : x.q)
                value *= 1.00001; // valid, slightly off the unit sphere
            OtAttitude first{}, second{};
            assert(ot_attitude(&x, &first));
            derivative_check(x, pose, first);
            for (double& value : x.q)
                value = -value;
            assert(ot_attitude(&x, &second));
            for (unsigned i = 0; i < 3; ++i) {
                near(first.feedforward[i], second.feedforward[i]);
                near(first.body_rate[i], second.body_rate[i]);
            }
        }
    }
}

static void baseline_and_limits(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        OtAttitudeInput x = {
            .q = {1.}, .yaw_rate = -.12 * sign, .heading_gain = 1., .roll_rate = .12 * sign};
        OtAttitude y{}, legacy{};
        assert(ot_attitude(&x, &legacy));
        assert(legacy.feedforward[0] == x.roll_rate && legacy.feedforward[1] == 0.);
        assert(legacy.feedforward[2] == x.yaw_rate);
        x.pitch_rate = -0.;
        assert(ot_attitude(&x, &y) && !memcmp(&legacy, &y, sizeof y));
        // Above the old roll-rate domain and up to the new inclusive boundary.
        x.roll_rate = sign * nextafter(.12, HUGE_VAL);
        assert(ot_attitude(&x, &y) && y.body_rate[0] == x.roll_rate);
        x.yaw_rate = 0.;
        x.roll = .44 * sign;
        x.roll_rate = .30 * sign;
        assert(ot_attitude(&x, &y) && y.body_rate[0] == sign * .90);
        x.roll = x.roll_rate = 0.;
        x.pitch = .44 * sign;
        x.pitch_rate = .32 * sign;
        assert(ot_attitude(&x, &y) && y.body_rate[1] == sign * .90);
        x.pitch = x.pitch_rate = 0.;
        x.yaw = 2.9 * sign;
        x.yaw_rate = .12 * sign;
        assert(ot_attitude(&x, &y) && y.body_rate[2] == sign * .40);
    }
}

static void reconstruct(void)
{
    const double poses[][3] = {{.18, -.22, 2.9}, {-.33, .11, -1.6}, {.26, .08, -3.1},
                               {-.10, .27, .05}, {.01, .02, 0.},    {-.28, -.27, 2.1}};
    for (unsigned i = 0; i < 6; ++i)
        for (unsigned j = 0; j < 6; ++j) {
            const double *a = poses[i], *b = poses[j];
            OtAttitudeInput x = {.roll = b[0], .pitch = b[1], .yaw = b[2], .heading_gain = .8};
            body(&x, a[0], a[1], a[2]);
            OtAttitude y;
            assert(ot_attitude(&x, &y));
            double measured[3][3], desired[3][3], twist[3][3];
            rotation(a[0], a[1], a[2], measured);
            rotation(b[0], b[1], b[2], desired);
            rotation(0., 0., y.heading_error, twist);
            const double angle = hypot(y.tilt_error[0], y.tilt_error[1]);
            double u = 1., v = 0.;
            if (angle > 1.e-12) {
                u = y.tilt_error[0] / angle;
                v = y.tilt_error[1] / angle;
            }
            const double c = cos(angle), s = sin(angle), d = 1. - c;
            const double tilt[3][3] = {{c + d * u * u, d * u * v, s * v},
                                       {d * u * v, c + d * v * v, -s * u},
                                       {-s * v, s * u, c}};
            for (unsigned r = 0; r < 3; ++r)
                for (unsigned k = 0; k < 3; ++k) {
                    double z = 0.;
                    for (unsigned m = 0; m < 3; ++m)
                        for (unsigned n = 0; n < 3; ++n)
                            z += measured[r][m] * tilt[m][n] * twist[n][k];
                    near(z, desired[r][k]);
                }
        }
}
static void rejected(void)
{
    OtAttitudeInput x = {.heading_gain = 1.};
    OtAttitude y, before;
    memset(&y, 0x37, sizeof y);
    memcpy(&before, &y, sizeof y);
    assert(!ot_attitude(&x, &y));
    body(&x, pi, 0., 0.);
    assert(!ot_attitude(&x, &y));
    body(&x, 0., 0., 0.);
    x.yaw_rate = .121;
    assert(!ot_attitude(&x, &y));
    x.yaw_rate = 0.;
    for (int sign = -1; sign <= 1; sign += 2) {
        x.roll_rate = sign * nextafter(.30, HUGE_VAL);
        assert(!ot_attitude(&x, &y));
        x.roll_rate = sign * HUGE_VAL;
        assert(!ot_attitude(&x, &y));
        x.roll_rate = 0.;
        x.pitch_rate = sign * nextafter(.32, HUGE_VAL);
        assert(!ot_attitude(&x, &y));
        x.pitch_rate = sign * HUGE_VAL;
        assert(!ot_attitude(&x, &y));
        x.pitch_rate = 0.;
        x.yaw_rate = sign * nextafter(.12, HUGE_VAL);
        assert(!ot_attitude(&x, &y));
        x.yaw_rate = 0.;
    }
    x.roll_rate = NAN;
    assert(!ot_attitude(&x, &y));
    x.roll_rate = 0.;
    x.pitch_rate = NAN;
    assert(!ot_attitude(&x, &y));
    x.pitch_rate = 0.;
    x.q[3] = NAN;
    assert(!ot_attitude(&x, &y));
    assert(!memcmp(&y, &before, sizeof y));
    assert(!ot_attitude(NULL, &y) && !ot_attitude(&x, NULL));
}
int main(void)
{
    normal_and_twist();
    equivalent_and_feedforward();
    aligned_rates();
    misaligned_rates();
    baseline_and_limits();
    reconstruct();
    rejected();
    puts("PASS attitude normal, heading twist, feed-forward projection and rejection");
    return 0;
}
