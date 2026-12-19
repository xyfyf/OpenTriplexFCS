// SPDX-License-Identifier: GPL-3.0-or-later
// 分配后检查 / Assess a proposed common tilt with an actual six-station split.
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
inline constexpr double example_projected_support = .95;

struct VectorPoint {
    Attitude attitude{};
    Actuators measured{}, previous{};
    StationValues allocated_thrust_n{};
    std::optional<ThrustLimits> limits{};
    double course_rad{}, mass_kg{}, wing_fraction{};
    double floor_fraction{}, proposed_tilt_rad{};
};

// Requires an enabled (.90..1) policy. This single-frame calculation
// checks the station travel box. It cannot infer motor delivery or
// simultaneous moment authority from a scalar projection.
[[nodiscard]] std::optional<OtVectorReport> assess_vector(const VectorPoint& point) noexcept;
[[nodiscard]] bool same_vector_report(const OtVectorReport& a, const OtVectorReport& b) noexcept;
[[nodiscard]] constexpr bool vector_limited(const OtVectorReport& report) noexcept
{
    return (report.flags & (OT_VECTOR_HELD | OT_VECTOR_SHORT)) != 0u;
}
} // namespace opentriplex
