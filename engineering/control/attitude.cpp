// SPDX-License-Identifier: GPL-3.0-or-later
// Align the body normal and then correct rotation about that normal.
// This is a body attitude objective, not an assumption that the total
// force of a tilting propulsor always points along body -Z.
#include "wing_internal.h"

namespace wing
{
namespace
{
struct Quaternion {
    double w, x, y, z;
    Quaternion inverse() const { return {w, -x, -y, -z}; }
    Quaternion operator*(const Quaternion& b) const
    {
        return {w * b.w - (x * b.x + y * b.y + z * b.z), w * b.x + x * b.w + (y * b.z - z * b.y),
                w * b.y + y * b.w + (z * b.x - x * b.z), w * b.z + z * b.w + (x * b.y - y * b.x)};
    }
};
Quaternion target(const OtAttitudeInput& r)
{
    const double sr = sin(r.roll * .5), cr = cos(r.roll * .5);
    const double sp = sin(r.pitch * .5), cp = cos(r.pitch * .5);
    const double sy = sin(r.yaw * .5), cy = cos(r.yaw * .5);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy};
}
} // namespace
} // namespace wing

extern "C" bool ot_attitude(const OtAttitudeInput *input, OtAttitude *out)
{
    using namespace wing;
    if (!input || !out)
        return false;
    const OtAttitudeInput& r = *input;
    if (!bounded(r.roll, .44) || !bounded(r.pitch, .44) || !bounded(r.yaw, pi) ||
        !bounded(r.yaw_rate, .12) || !bounded(r.roll_rate, .30) || !bounded(r.pitch_rate, .32) ||
        !ok(r.heading_gain, .1, 2.))
        return false;
    double norm = 0.;
    for (double value : r.q) {
        if (!bounded(value, 1.001))
            return false;
        norm += value * value;
    }
    if (!ok(norm, .9999, 1.0001))
        return false;
    const double k = 1. / sqrt(norm);
    Quaternion q{r.q[0] * k, r.q[1] * k, r.q[2] * k, r.q[3] * k};
    // The direction of the target body Z in the measured body frame.
    const Quaternion relative = q.inverse() * target(r);
    const double dx = 2. * (relative.x * relative.z + relative.w * relative.y);
    const double dy = 2. * (relative.y * relative.z - relative.w * relative.x);
    const double dz = clamp(1. - 2. * (relative.x * relative.x + relative.y * relative.y), -1., 1.);
    if (dz < .20)
        return false; // Outside local capture, no inversion strategy.
    const double scalar = sqrt(.5 * (1. + dz));
    const Quaternion tilt{scalar, -dy / (2. * scalar), dx / (2. * scalar), 0.};
    const Quaternion twist = tilt.inverse() * relative;
    const double sine = hypot(tilt.x, tilt.y);
    const double angle = 2. * atan2(sine, scalar);
    const double scale = sine > 1.e-9 ? angle / sine : 2.;
    OtAttitude y{};
    y.tilt_error[0] = tilt.x * scale;
    y.tilt_error[1] = tilt.y * scale;
    // This expression is invariant under q -> -q. Select the positive
    // direction at the half-turn ambiguity so signed zero cannot decide.
    y.heading_error = atan2(2. * twist.w * twist.z, twist.w * twist.w - twist.z * twist.z);
    if (fabs(y.heading_error) > pi - 1.e-12)
        y.heading_error = pi;
    y.heading_weight = 1. - .85 * ramp(angle, .08, .35);
    // Project the NED heading derivative onto all three body axes.
    y.feedforward[0] = 2. * (q.x * q.z - q.w * q.y) * r.yaw_rate;
    y.feedforward[1] = 2. * (q.y * q.z + q.w * q.x) * r.yaw_rate;
    y.feedforward[2] = (1. - 2. * (q.x * q.x + q.y * q.y)) * r.yaw_rate;
    // Roll is about the desired body X axis. Express that axis in the
    // measured body frame before adding the turn-entry rate.
    const auto& a = relative;
    y.feedforward[0] += (1. - 2. * (a.y * a.y + a.z * a.z)) * r.roll_rate;
    y.feedforward[1] += 2. * (a.x * a.y + a.w * a.z) * r.roll_rate;
    y.feedforward[2] += 2. * (a.x * a.z - a.w * a.y) * r.roll_rate;
    // ZYX 欧拉角的俯仰轴是航向旋转后的 Y 轴，尚未随滚转倾斜。
    // Rz(yaw) e_y in NED, rotated into the current body by q^-1.
    // Skip the addition for a zero pitch derivative to retain the
    // previous two-axis arithmetic, including the sign of a zero.
    if (r.pitch_rate != 0.) {
        const Quaternion axis_ned{0., -sin(r.yaw), cos(r.yaw), 0.};
        const Quaternion axis_body = q.inverse() * axis_ned * q;
        y.feedforward[0] += axis_body.x * r.pitch_rate;
        y.feedforward[1] += axis_body.y * r.pitch_rate;
        y.feedforward[2] += axis_body.z * r.pitch_rate;
    }
    for (unsigned i = 0; i < 2; ++i)
        y.body_rate[i] = clamp(3.6 * y.tilt_error[i] + y.feedforward[i], -.90, .90);
    y.body_rate[2] =
        clamp(y.heading_weight * r.heading_gain * y.heading_error + y.feedforward[2], -.40, .40);
    *out = y;
    return true;
}
