// SPDX-License-Identifier: GPL-3.0-or-later
// 三轴积分增量的共同力矩预算 / Shared reserve for simultaneous PID updates.
#pragma once
#include <array>
#include <optional>

namespace opentriplex
{
struct IntegralRequest {
    // Roll, pitch and yaw integral contributions after retention and
    // after signed per-axis allocation feedback, respectively.
    std::array<double, 3> retained_rad_s2{}, candidate_rad_s2{};
    std::array<double, 3> inertia_kg_m2{}, floor_nm{};
    double box_scale{}; // smallest feasible scale over the eight moment-box corners
};

struct IntegralBudget {
    std::array<double, 3> accepted_rad_s2{};
    double growth_fraction{};                        // one scale for all growth after unwinding
    unsigned limited_mask{}, unwind_exceeded_mask{}; // bits 0..2 are roll, pitch, yaw
};

// Reserve the requested moment box first. Unwinding toward zero always
// takes priority. An over-budget unwind stops all growth but is itself
// accepted. limited_mask marks only changes to the supplied candidate.
// Both integrals must be within +/-1 rad/s^2. Valid inertia is [1, 1e6]
// kg m^2, floor [0.01, 1e5] N m and scale [0, 1e9]. Invalid input fails.
[[nodiscard]] std::optional<IntegralBudget> limit_integral(const IntegralRequest& request) noexcept;
} // namespace opentriplex
