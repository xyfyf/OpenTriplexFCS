// SPDX-License-Identifier: GPL-3.0-or-later
#include "VectorSupport.hpp"
#include "DirectionalAuthority.hpp"
#include "PropulsionAxes.hpp"
#include "TiltReach.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
constexpr double roundoff_n = 1.e-8;

bool valid(const VectorPoint& x) noexcept
{
    if (!x.measured.within_limits() || !x.previous.valid_command() ||
        !(x.mass_kg >= 1600. && x.mass_kg <= 3000.) ||
        !(x.wing_fraction >= -1. && x.wing_fraction <= 2.) ||
        !(x.floor_fraction >= .90 && x.floor_fraction <= 1.) ||
        !(x.proposed_tilt_rad >= 0. && x.proposed_tilt_rad <= F11_HALF_PI) ||
        (x.limits && !x.limits->reachable_from(x.previous)))
        return false;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double issued = x.allocated_thrust_n[i];
        const double cap = x.limits ? x.limits->upper_n[i] : 7000.;
        if (!(issued >= 0. && issued <= cap &&
              std::abs(issued - x.previous.thrust_newtons[i]) <= F11_THRUST_STEP_N + 1.e-9))
            return false;
    }
    return true;
}

bool in_range(const DirectionalAuthority& bounds, double actual_n) noexcept
{
    return actual_n >= bounds.minimum_n - roundoff_n && actual_n <= bounds.maximum_n + roundoff_n;
}
} // namespace

std::optional<OtVectorReport> assess_vector(const VectorPoint& x) noexcept
{
    if (!valid(x))
        return std::nullopt;
    const auto axes = propulsion_axes(x.attitude, x.measured.tilt_radians, x.course_rad);
    if (!axes)
        return std::nullopt;

    // 1. Separate the actual readback from the new thrust assignment at
    // the very same angles. Only the former is measured support.
    const auto measured = resolve_thrust(*axes, x.measured.thrust_newtons);
    const auto allocated = resolve_thrust(*axes, x.allocated_thrust_n);
    if (!measured || !allocated)
        return std::nullopt;

    // 2. Two independent projections at the actual sum. The most upward
    // split is generally different from the most forward split.
    const double total =
        std::accumulate(x.allocated_thrust_n.begin(), x.allocated_thrust_n.end(), 0.);
    const auto up = directional_authority(axes->up, x.previous.thrust_newtons, x.limits, total);
    const auto along =
        directional_authority(axes->along, x.previous.thrust_newtons, x.limits, total);
    if (!up || !along || !in_range(*up, allocated->up_n) || !in_range(*along, allocated->along_n))
        return std::nullopt;

    // 3. Do not credit excess wing support against downward rotor force.
    // The weakest point may combine some measured and some commanded
    // angles, even if both complete endpoint vectors meet the requirement.
    const double required = std::max(0., x.floor_fraction - x.wing_fraction) * x.mass_kg * F11_G;
    const double last = x.previous.tilt_radians[0];
    const auto reach = solve_tilt_reach(x.attitude, x.measured.tilt_radians, x.allocated_thrust_n,
                                        last, x.proposed_tilt_rad, required);
    if (!reach)
        return std::nullopt;
    unsigned flags = OT_VECTOR_ACTIVE;
    if (x.proposed_tilt_rad < last)
        flags |= OT_VECTOR_BACK;
    if (reach->limited)
        flags |= OT_VECTOR_HELD;
    if (!reach->feasible)
        flags |= OT_VECTOR_SHORT;
    if (allocated->up_n + roundoff_n < required)
        flags |= up->maximum_n + roundoff_n < required ? OT_VECTOR_TOTAL : OT_VECTOR_SPLIT;

    return OtVectorReport{.flags = flags,
                          .course_rad = x.course_rad,
                          .floor_fraction = x.floor_fraction,
                          .required_up_n = required,
                          .total_n = total,
                          .measured_up_n = measured->up_n,
                          .measured_along_n = measured->along_n,
                          .measured_right_n = measured->right_n,
                          .allocated_up_n = allocated->up_n,
                          .allocated_along_n = allocated->along_n,
                          .allocated_right_n = allocated->right_n,
                          .min_up_n = up->minimum_n,
                          .max_up_n = up->maximum_n,
                          .min_along_n = along->minimum_n,
                          .max_along_n = along->maximum_n,
                          .previous_up_n = reach->previous_up_n,
                          .proposed_up_n = reach->proposed_up_n,
                          .allowed_up_n = reach->allowed_up_n,
                          .margin_n = reach->allowed_up_n - required,
                          .previous_tilt_rad = last,
                          .proposed_tilt_rad = x.proposed_tilt_rad,
                          .allowed_tilt_rad = reach->allowed_tilt_rad};
}

bool same_vector_report(const OtVectorReport& a, const OtVectorReport& b) noexcept
{
    return a.flags == b.flags && a.course_rad == b.course_rad &&
           a.floor_fraction == b.floor_fraction && a.required_up_n == b.required_up_n &&
           a.total_n == b.total_n && a.measured_up_n == b.measured_up_n &&
           a.measured_along_n == b.measured_along_n && a.measured_right_n == b.measured_right_n &&
           a.allocated_up_n == b.allocated_up_n && a.allocated_along_n == b.allocated_along_n &&
           a.allocated_right_n == b.allocated_right_n && a.min_up_n == b.min_up_n &&
           a.max_up_n == b.max_up_n && a.min_along_n == b.min_along_n &&
           a.max_along_n == b.max_along_n && a.previous_up_n == b.previous_up_n &&
           a.proposed_up_n == b.proposed_up_n && a.allowed_up_n == b.allowed_up_n &&
           a.margin_n == b.margin_n && a.previous_tilt_rad == b.previous_tilt_rad &&
           a.proposed_tilt_rad == b.proposed_tilt_rad && a.allowed_tilt_rad == b.allowed_tilt_rad;
}
} // namespace opentriplex
