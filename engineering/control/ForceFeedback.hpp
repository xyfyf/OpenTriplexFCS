// SPDX-License-Identifier: GPL-3.0-or-later
// 按方向处理积分饱和 / One frozen observation and one issued command.
#pragma once
#include "ForceWindow.hpp"
#include "PropulsionAxes.hpp"

namespace opentriplex
{
struct ForceObservation {
    Attitude attitude{};
    StationValues measured_tilt_rad{}, previous_n{}, issued_n{};
    std::optional<ThrustLimits> limits{};
    double pitch_shortfall_nm{};
};

struct ForceDecision {
    OtForceReport report{};
    F11IntegralValues accepted{};
};

// Inputs are a tentative integration step and the final motor vector.
// The upward target already excludes measured wing lift. The available
// intervals ignore moment constraints. The issued vector includes them.
[[nodiscard]] std::optional<ForceDecision>
force_feedback(const F11ForceTrial& trial, const ForceObservation& observation) noexcept;
[[nodiscard]] bool same_force_report(const OtForceReport& a, const OtForceReport& b) noexcept;
} // namespace opentriplex
