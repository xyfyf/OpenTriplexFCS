// SPDX-License-Identifier: GPL-3.0-or-later
#include "ResponseModel.hpp"
#include "CommandFeedback.hpp"
#include "wing_internal.h"
#include "../../runtime/src/tilt_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex::dynamic
{
namespace
{
struct Arm {
    double x, y, torque;
};

// Four fixed vertical stations fore/aft, then two horizontal pushers.
// These are synthetic dimensions in metres, not an aircraft definition.
constexpr Arm lift_cruise[] = {
    {1.6, -2.4, .08}, {1.6, 2.4, -.08}, {-1.6, -2.4, -.08}, {-1.6, 2.4, .08},
    {-1., -1.8, .08}, {-1., 1.8, -.08}
};

Arm station(Configuration type, unsigned j) noexcept
{
    return type == Configuration::TiltSix ? Arm{station_x[j], station_y[j], reaction[j]}
                                           : lift_cruise[j];
}
} // namespace

bool axes_valid(Configuration type, const F11Actuators& a) noexcept
{
    if (!f11_bounds(&a))
        return false;
    if (type == Configuration::TiltSix)
        return true;
    if (type != Configuration::LiftFourCruiseTwo)
        return false;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (a.tilt[j] != (j < 4u ? 0. : F11_HALF_PI))
            return false;
    return true;
}

bool populate(Configuration type, const F11Sense& m, const Wrench& demand,
              const F11Actuators& predicted, ResponseProblem& p) noexcept
{
    // A zero effector vector isolates the airframe bias (including CG).
    const auto bias = issued_effort(m, {});
    if (!bias)
        return false;
    p.target[0] = demand.forward_n;
    p.target[1] = demand.up_n;
    p.target[2] = demand.roll_nm - (*bias)[1];
    p.target[3] = demand.pitch_nm - (*bias)[2];
    p.target[4] = demand.yaw_nm - (*bias)[3];
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const auto arm = station(type, j);
        const double x = arm.x - m.cg[0], y = arm.y - m.cg[1];
        const double f = std::sin(predicted.tilt[j]), u = std::cos(predicted.tilt[j]);
        p.b[0][j] = f;
        p.b[1][j] = u;
        p.b[2][j] = -y * u - arm.torque * f;
        p.b[3][j] = x * u - m.cg[2] * f;
        p.b[4][j] = -y * f + arm.torque * u;
    }
    const double qs = .5 * m.density * m.speed * m.speed * wing::area;
    p.b[2][6] = .8 * qs;
    p.b[2][7] = -.8 * qs;
    p.b[3][8] = p.b[3][9] = .308 * qs;
    p.b[4][8] = .6 * qs;
    p.b[4][9] = -.6 * qs;
    return true;
}

Wrench residual(Configuration type, const F11Sense& m, const Wrench& demand,
                const F11Actuators& actual) noexcept
{
    // Independent of the optimizer's columns. Use the existing airframe
    // and surface check, then r cross F and shaft reaction per station.
    F11Actuators surfaces{};
    std::copy_n(actual.surface, F11_SURFACES, surfaces.surface);
    const auto air = issued_effort(m, surfaces);
    if (!air)
        return {NAN, NAN, NAN, NAN, NAN};
    auto error = demand;
    error.roll_nm -= (*air)[1];
    error.pitch_nm -= (*air)[2];
    error.yaw_nm -= (*air)[3];
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const auto arm = station(type, j);
        const double x = arm.x - m.cg[0], y = arm.y - m.cg[1], z = -m.cg[2];
        const double fx = actual.thrust[j] * std::sin(actual.tilt[j]);
        const double fz = -actual.thrust[j] * std::cos(actual.tilt[j]);
        error.forward_n -= fx;
        error.up_n += fz;
        error.roll_nm -= y * fz - fx * arm.torque;
        error.pitch_nm -= z * fx - x * fz;
        error.yaw_nm -= -y * fx - fz * arm.torque;
    }
    return error;
}

double support(const F11Sense& m, const F11Actuators& predicted) noexcept
{
    const auto& q = m.nav.q;
    const double up = 1. - 2. * (q[1] * q[1] + q[2] * q[2]);
    const double forward = 2. * (q[0] * q[2] - q[1] * q[3]);
    const double side = 2. * (q[0] * q[1] + q[2] * q[3]);
    if (up <= 0.)
        return 0.;
    const auto projection = [&](double a) { return up * std::cos(a) + forward * std::sin(a); };
    double force = 0.;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double least = std::min(projection(m.feedback.tilt[j]), projection(predicted.tilt[j]));
        force += std::min(least * m.feedback.thrust[j], least * predicted.thrust[j]);
    }
    const double lift = .5 * m.density * m.speed * m.speed * wing::area * wing::cl_limit;
    const double weight = m.mass * F11_G;
    return std::min(m.wing_fraction, lift * up / std::hypot(up, side) / weight) + force / weight;
}

double steady_ceiling(const F11Sense& m, const F11Actuators& held,
                      const F11ThrustLimits& limits) noexcept
{
    // Optimistic bound at frozen attitude and wing loading. Ignore all
    // moment requirements, and do not count residual thrust after failure.
    auto best = m;
    const auto& q = m.nav.q;
    const double up = 1. - 2. * (q[1] * q[1] + q[2] * q[2]);
    const double forward = 2. * (q[0] * q[2] - q[1] * q[3]);
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double angle = (m.jammed & (1u << j)) ? m.feedback.tilt[j] : held.tilt[j];
        const double axis = up * std::cos(angle) + forward * std::sin(angle);
        const double cap = limits.active ? limits.upper_n[j] : 7000.;
        best.feedback.tilt[j] = angle;
        best.feedback.thrust[j] = (m.unavailable & (1u << j)) || axis <= 0. ? 0. : cap;
    }
    return support(best, best.feedback);
}
} // namespace opentriplex::dynamic
