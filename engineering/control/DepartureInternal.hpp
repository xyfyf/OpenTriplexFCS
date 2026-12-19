// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "Departure.hpp"

namespace opentriplex::departure
{
inline constexpr double peak = 1.8;
inline constexpr double jerk = .60;
inline constexpr unsigned clear_dwell = 40u;
inline constexpr unsigned release_dwell = 20u;
inline constexpr unsigned stalled_limit = 500u;
inline constexpr unsigned warning_limit = 400u;
inline constexpr unsigned timeout = 9000u;

bool valid_reference(const OtLaunchState& state, double plan_speed) noexcept;
bool step_reference(OtLaunchState& state, double plan_speed, double lead_target, double seconds,
                    OtLaunchReport& report) noexcept;
bool stop_demand(const OtLaunchState& state, double measured_mps, double& distance_m) noexcept;
} // namespace opentriplex::departure
