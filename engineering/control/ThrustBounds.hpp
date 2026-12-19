// SPDX-License-Identifier: GPL-3.0-or-later
// Private helpers shared by lift prediction, allocation and command checks.
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
struct ThrustTravel {
    StationValues lower{}, upper{};
    double minimum{}, maximum{};
    // Split the available change in proportion to remaining station travel.
    [[nodiscard]] StationValues split(double total_n) const noexcept;
};

[[nodiscard]] std::optional<ThrustTravel>
thrust_travel(const StationValues& previous_n, const std::optional<ThrustLimits>& limits) noexcept;

[[nodiscard]] bool valid_thrust_bounds(const F11Actuators& previous,
                                       const F11ThrustLimits& limits) noexcept;
[[nodiscard]] double thrust_upper_bound(const F11Actuators& previous, const F11ThrustLimits& limits,
                                        unsigned station) noexcept;
} // namespace opentriplex
