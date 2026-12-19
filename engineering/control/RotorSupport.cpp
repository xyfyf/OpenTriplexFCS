// SPDX-License-Identifier: GPL-3.0-or-later
// 旋翼垂直分力 / Project every measured thrust vector onto local up.
// A commanded common angle can differ from every measured nacelle.
#include "RotorSupport.hpp"
#include "FlightInputs.hpp"
#include "ThrustBounds.hpp"
#include <algorithm>
#include <cmath>
#include <span>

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

bool body_projection(std::span<const double, 4> q, VerticalProjection& projection) noexcept
{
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

double vertical_force_n(const VerticalProjection& axis,
                        std::span<const double, F11_STATIONS> thrust,
                        std::span<const double, F11_STATIONS> tilt) noexcept
{
    double upward = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        upward += thrust[i] * axis.fraction(tilt[i]);
    return upward;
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

std::optional<double> measured_rotor_fraction(const LaneSample& lane, double mass_kg) noexcept
{
    const auto& m = lane.measured;
    const auto& attitude = lane.navigation.attitude;
    const double q[]{attitude.w, attitude.x, attitude.y, attitude.z};
    VerticalProjection axis{};
    if (!(mass_kg >= 1600. && mass_kg <= 3000.) || !m.within_limits() || !body_projection(q, axis))
        return std::nullopt;
    return vertical_force_n(axis, m.thrust_newtons, m.tilt_radians) / (mass_kg * F11_G);
}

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
    if (!body_projection(sample.nav.q, axis) || !valid_thrust_bounds(previous, limits))
        return false;
    const double upward = vertical_force_n(axis, sample.feedback.thrust, sample.feedback.tilt);
    double capacity = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (std::abs(previous.tilt[i] - previous.tilt[0]) > 1.e-9)
            return false;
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
