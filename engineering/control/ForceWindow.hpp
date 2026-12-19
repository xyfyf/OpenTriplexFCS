// SPDX-License-Identifier: GPL-3.0-or-later
// 在保持最低支撑力时，求另一方向的可达分力区间。
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
struct ForceWindow {
    double lower_n{}, upper_n{};
    StationValues low_split_n{}, high_split_n{};
};

// Optimize projection dot thrust subject to support dot thrust >= minimum_support_n.
// Both axes use independent signed direction cosines in [-1, 1]. Total thrust
// may vary. Each endpoint includes a one-frame witness inside the slew and
// electrical limits. The witnesses impose no moment or side-force constraint.
// Invalid inputs, a floor outside [0, 100000] N or an infeasible floor return nullopt.
[[nodiscard]] std::optional<ForceWindow> force_window(const StationValues& projection,
                                                      const StationValues& support,
                                                      const StationValues& previous_n,
                                                      const std::optional<ThrustLimits>& limits,
                                                      double minimum_support_n) noexcept;
} // namespace opentriplex
