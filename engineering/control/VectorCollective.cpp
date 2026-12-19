// SPDX-License-Identifier: GPL-3.0-or-later
#include "VectorCollective.hpp"
#include "DirectionalAuthority.hpp"
#include "ThrustBounds.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
constexpr double maximum_n = 7000. * static_cast<double>(F11_STATIONS);
constexpr double tolerance_n = 1.e-8;

struct Axis {
    double along{}, up{};
};

Axis load_axis(const PropulsionAxes& axes, const StationValues& thrust) noexcept
{
    const double sum = std::accumulate(thrust.begin(), thrust.end(), 0.);
    Axis axis{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double weight = sum > 0. ? thrust[i] / sum : 1. / static_cast<double>(F11_STATIONS);
        axis.along += axes.along[i] * weight;
        axis.up += axes.up[i] * weight;
    }
    return axis;
}

double forward_weight(Axis measured) noexcept
{
    // Preserve the original conversion range, measured in the local
    // track plane. Side force never receives forward-thrust credit.
    const double angle = std::atan2(std::abs(measured.along), measured.up);
    const double u = std::clamp((angle - .65) / (1.38 - .65), 0., 1.);
    return u * u * (3. - 2. * u);
}

std::optional<double> fit(const CollectiveRequest& x, Axis axis, double weight) noexcept
{
    // Minimize (1-w)(U*T - up)^2 + w(A*T - along)^2 over nonnegative
    // total T. Do not add independent forward and vertical thrust demands.
    const double vertical = (1. - weight) * axis.up;
    const double forward = weight * axis.along;
    const double normal = vertical * axis.up + forward * axis.along;
    if (!(normal >= .01))
        return std::nullopt; // no credible control axis in this plane
    const double goal = (vertical * x.up_n + forward * x.along_n) / normal;
    return std::clamp(goal, 0., maximum_n);
}

// A single mean cosine cannot describe the smallest supported sum.
// At high tilt some stations may contribute downward force. Both ends
// of the permitted total can therefore be inside the slew box.
bool constrain_total(const CollectiveRequest& x, const PropulsionAxes& axes,
                     const ThrustTravel& box, VectorCollective& y) noexcept
{
    const auto interval = supported_totals(axes.up, x.previous_thrust_n, x.limits, x.minimum_up_n);
    if (!interval)
        return false;
    y.floor_possible = interval->possible;
    y.minimum_supported_n = interval->minimum_n;
    y.maximum_supported_n = interval->maximum_n;
    const double reachable = std::clamp(y.demand_n, box.minimum, box.maximum);
    // A horizontal motor may still control forward speed while contributing
    // no lift. Keep the closest total anywhere on the maximum-lift plateau.
    y.reachable_n = interval->possible
                        ? std::clamp(reachable, interval->minimum_n, interval->maximum_n)
                        : std::clamp(reachable, interval->best_total_n, interval->best_maximum_n);
    // Preserve the original signed saturation error whenever the
    // movement box already selects the preferred supported total.
    if (y.reachable_n != reachable) {
        y.demand_n = y.reachable_n;
        y.support_priority = true;
    }
    return true;
}

bool prioritize_lift(const CollectiveRequest& x, const PropulsionAxes& axes,
                     VectorCollective& y) noexcept
{
    const auto up = directional_authority(axes.up, x.previous_thrust_n, x.limits, y.reachable_n);
    auto projected = resolve_thrust(axes, y.preferred_n);
    if (!up || !projected)
        return false;
    const double deficit = x.minimum_up_n - projected->up_n;
    const double gain = up->maximum_n - projected->up_n;
    if (deficit > tolerance_n && gain > tolerance_n) {
        y.support_priority = true;
        // Convex interpolation preserves both total and station bounds.
        // Ask only for the smallest redistribution that reaches the floor.
        const double share = std::min(1., deficit / gain);
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            y.preferred_n[i] = std::lerp(y.preferred_n[i], up->maximum_thrust_n[i], share);
        projected = resolve_thrust(axes, y.preferred_n);
        if (!projected)
            return false;
    }
    const double sum = std::accumulate(y.preferred_n.begin(), y.preferred_n.end(), 0.);
    y.preferred_force = *projected;
    return std::abs(sum - y.reachable_n) <= tolerance_n &&
           (!y.floor_possible || projected->up_n + tolerance_n >= x.minimum_up_n) &&
           projected->up_n + tolerance_n >= std::min(x.minimum_up_n, up->maximum_n);
}
} // namespace

std::optional<VectorCollective> vector_collective(const CollectiveRequest& x) noexcept
{
    if (!(std::abs(x.along_n) <= 100000. && std::abs(x.up_n) <= 100000. && x.minimum_up_n >= 0. &&
          x.minimum_up_n <= 100000.))
        return std::nullopt;
    const auto axes = propulsion_axes(x.attitude, x.measured_tilt_rad, x.course_rad);
    const auto box = thrust_travel(x.previous_thrust_n, x.limits);
    if (!axes || !box || !resolve_thrust(*axes, x.measured_thrust_n))
        return std::nullopt;

    // 先用实测分配估计推力方向，再用下一帧能达到的分配修正一次。
    // The two fits share the same measured transition weight. A cap can
    // change the force direction, but cannot advance the tilt schedule.
    const auto observed = load_axis(*axes, x.measured_thrust_n);
    const double weight = forward_weight(observed);
    const auto initial = fit(x, observed, weight);
    if (!initial)
        return std::nullopt;
    const auto expected = load_axis(*axes, box->split(*initial));
    const auto desired = fit(x, expected, weight);
    if (!desired)
        return std::nullopt;
    VectorCollective y{.demand_n = *desired,
                       .forward_weight = weight,
                       .axis_up = expected.up,
                       .axis_along = expected.along};
    if (!constrain_total(x, *axes, *box, y))
        return std::nullopt;
    y.preferred_n = box->split(y.reachable_n);
    if (!prioritize_lift(x, *axes, y))
        return std::nullopt;
    return y;
}
} // namespace opentriplex
