// SPDX-License-Identifier: GPL-3.0-or-later
// 旋翼垂直分力 / Project every measured thrust vector onto local up.
// A commanded common angle can differ from every measured nacelle.
#include "RotorSupport.hpp"
#include "ThrustBounds.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
struct VerticalProjection {
    double forward, up;

    [[nodiscard]] double fraction(double tilt) const noexcept
    {
        return forward * std::sin(tilt) + up * std::cos(tilt);
    }
};

bool body_projection(const C10Estimate& state, VerticalProjection& projection) noexcept
{
    const auto& q = state.q;
    double norm = 0.;
    for (double component : q)
        norm += component * component;
    if (!(norm >= .9999 && norm <= 1.0001))
        return false;
    // Body thrust is [T sin(tilt), 0, -T cos(tilt)]. Project with
    // the third row of body-to-NED and change sign once for local up.
    projection.forward = 2. * (q[0] * q[2] - q[1] * q[3]) / norm;
    projection.up = 1. - 2. * (q[1] * q[1] + q[2] * q[2]) / norm;
    return projection.up > 0.;
}

double support_ceiling(const VerticalProjection& axis, double required, double capacity,
                       bool& possible) noexcept
{
    const double center = std::atan2(axis.forward, axis.up);
    const double peak_angle = std::clamp(center, 0., F11_HALF_PI);
    const double peak = capacity * axis.fraction(peak_angle);
    possible = required <= peak;
    if (!possible)
        return peak_angle;

    // Solve T * R * cos(tilt - center) = required on the decreasing
    // branch. Do not manufacture extra vertical support from pitch.
    const double amplitude = capacity * std::hypot(axis.forward, axis.up);
    const double ratio = std::clamp(required / amplitude, 0., 1.);
    return std::clamp(center + std::acos(ratio), peak_angle, F11_HALF_PI);
}
} // namespace

bool rotor_support(const F11Sense& sample, const F11Actuators& previous, OtRotorSupport& result,
                   const F11ThrustLimits& limits) noexcept
{
    if (!(sample.mass >= 1600. && sample.mass <= 3000.) ||
        !(sample.wing_fraction >= -1. && sample.wing_fraction <= 2.) ||
        !f11_bounds(&sample.feedback) || !f11_bounds(&previous) || sample.unavailable ||
        sample.supply_lost || sample.jammed || sample.synchronize || sample.retain ||
        sample.inhibit_unloading || sample.locked_surface || sample.layout > 1u)
        return false;
    VerticalProjection axis{};
    if (!body_projection(sample.nav, axis) || !valid_thrust_bounds(previous, limits))
        return false;
    double upward = 0., capacity = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (std::abs(previous.tilt[i] - previous.tilt[0]) > 1.e-9)
            return false;
        upward += sample.feedback.thrust[i] * axis.fraction(sample.feedback.tilt[i]);
        // The previous publication, never the lagged measurement,
        // defines the mathematical upper bound on the next request.
        capacity += thrust_upper_bound(previous, limits, i);
    }
    const double weight = sample.mass * F11_G;
    const double required = std::max(0., 1. - sample.wing_fraction) * weight;
    bool possible = false;
    const double ceiling = support_ceiling(axis, required, capacity, possible);
    result = {.active = 1,
              .can_support = possible ? 1u : 0u,
              .measured_fraction = upward / weight,
              .combined_fraction = sample.wing_fraction + upward / weight,
              .thrust_bound_n = capacity,
              .tilt_ceiling = ceiling};
    return true;
}
} // namespace opentriplex
