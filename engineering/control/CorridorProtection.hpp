// SPDX-License-Identifier: GPL-3.0-or-later
// 航迹边界 / Lateral authority on the original mission line or arc.
#pragma once
#include "wing.h"

namespace opentriplex
{
// Research assumptions only. The horizontal controller has no knowledge
// of obstacle clearance, terrain, flight permits or physical roll response.
inline constexpr OtCorridorLimits example_corridor{.half_width_m = 35., .response_s = 1.5};
} // namespace opentriplex

namespace wing
{
[[nodiscard]] bool valid_corridor_limits(const OtCorridorLimits& limits) noexcept;
[[nodiscard]] bool valid_corridor_history(const OtCorridorHistory& history) noexcept;
[[nodiscard]] bool valid_corridor_request(const OtFlightRequest& request) noexcept;
[[nodiscard]] bool valid_corridor_report(const OtCorridorReport& report, double authority,
                                         double command) noexcept;
[[nodiscard]] bool corridor_flags_match(const OtCorridorReport& report, unsigned flags) noexcept;
// Run after reserving lift for climb, before bank and yaw feed-forward.
// A selected heading may replace the active path with a moving tangent.
// Its zero position error must never erase the mission corridor error.
[[nodiscard]] bool protect_corridor(OtCorridorHistory& history, const OtWingInput& input,
                                    OtWingCommand& command) noexcept;
} // namespace wing
