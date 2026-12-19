// SPDX-License-Identifier: GPL-3.0-or-later
// 固定总推力下的单轴分力范围 / One signed force component at a fixed total.
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
struct DirectionalAuthority {
    double minimum_n{}, maximum_n{};
    StationValues minimum_thrust_n{}, maximum_thrust_n{};
};

// Each projection is a signed direction cosine in [-1, 1]. Each endpoint
// includes a complete six-station allocation. These are independent
// single-axis bounds and do not imply simultaneous moment authority.
// Returns nullopt for invalid inputs or an unreachable total. Up to
// 1e-8 N of summation error is tolerated only at the total-force boundary.
[[nodiscard]] std::optional<DirectionalAuthority>
directional_authority(const StationValues& projection, const StationValues& previous_n,
                      const std::optional<ThrustLimits>& limits, double total_n) noexcept;

struct SupportedTotals {
    double minimum_n{}, maximum_n{}, best_total_n{}, best_maximum_n{}, maximum_up_n{};
    bool possible{};
};

// Closed interval of total thrusts admitting the requested upward force.
// [best_total_n, best_maximum_n] is the full range of totals attaining
// maximum_up_n. If no total meets the floor, possible is false and
// minimum_n and maximum_n are zero. Both peak totals remain available.
// Invalid inputs return nullopt. required_up_n must lie in [0, 100000].
[[nodiscard]] std::optional<SupportedTotals>
supported_totals(const StationValues& projection, const StationValues& previous_n,
                 const std::optional<ThrustLimits>& limits, double required_up_n) noexcept;
} // namespace opentriplex
