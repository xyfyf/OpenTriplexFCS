// SPDX-License-Identifier: GPL-3.0-or-later
// 风变化观测先于接管判定，航向修正后于转弯限幅。
// Observe before handover. Apply yaw only after lateral limits are known.
#pragma once
#include "wing.h"

namespace wing
{
[[nodiscard]] double gust_reserve(const OtWingCommand& y) noexcept;
// One observation per advancing control release. The wind sample itself
// may repeat. A disabled clock clears the trend and its history.
[[nodiscard]] bool observe_wind(OtWindHistory& history, const OtWingInput& sample, bool gap,
                                OtWindResponse& report) noexcept;
// Publication and generation must apply the same inhibit conditions.
[[nodiscard]] bool wind_steering_permitted(const OtWingInput& sample,
                                           const OtWingCommand& command) noexcept;
[[nodiscard]] bool update_wind_heading(double& previous, const OtWingInput& sample,
                                       OtWingCommand& command) noexcept;
[[nodiscard]] bool valid_wind_response(const OtWindResponse& report, double coordinated) noexcept;
[[nodiscard]] bool same_wind_response(const OtWindResponse& a, const OtWindResponse& b) noexcept;
[[nodiscard]] bool compatible_wind(const OtWindResponse& a, const OtWindResponse& b) noexcept;
[[nodiscard]] bool respects_forecast(const OtWingCommand& command,
                                     const OtWingCommand& limit) noexcept;
} // namespace wing
