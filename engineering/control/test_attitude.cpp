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
    x.q[3] = NAN;
    assert(!ot_attitude(&x, &y));
    assert(!memcmp(&y, &before, sizeof y));
    assert(!ot_attitude(NULL, &y) && !ot_attitude(&x, NULL));
}
int main(void)
{
    normal_and_twist();
    equivalent_and_feedforward();
    reconstruct();
    rejected();
    puts("PASS attitude normal, heading twist, feed-forward projection and rejection");
    return 0;
}
