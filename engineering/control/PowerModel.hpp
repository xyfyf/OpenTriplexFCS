// SPDX-License-Identifier: GPL-3.0-or-later
// Shared primitives. Planning and final admission use separate intervals
// and different inputs, but the electrical proxy itself must agree.
#pragma once
#include "PowerBudget.hpp"

namespace opentriplex::power_model
{
inline constexpr unsigned all_zones = (1u << zone_count) - 1u;
inline constexpr Microseconds longest_interval = 2u * FlightController::period_us;
PowerStatus check_supply(const PowerAvailability& supply, unsigned& unavailable) noexcept;
void extend_bound(Actuators& upper, const Actuators& sample) noexcept;
bool estimate_load(unsigned layout, const Actuators& upper, double airspeed,
                   ZoneValues& kw) noexcept;
double remaining_credit(const ZoneRating& zone, double credit_kj, double kw,
                        Microseconds elapsed_us) noexcept;
} // namespace opentriplex::power_model
