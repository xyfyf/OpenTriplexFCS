// SPDX-License-Identifier: GPL-3.0-or-later
// 沿飞行轨迹观测到的风速变化 / Wind sampled along the aircraft trajectory.
#pragma once
#include "wind_trend.h"

namespace opentriplex
{
// The independent variable is acquisition time, never controller ticks.
// Keep nine anchors at least 50 ms apart. Five anchors spanning at least
// 300 ms are required. A sample or release gap over 150 ms restarts the fit.
// Fresh repeats can retain an existing estimate but cannot mature a fit.
// An invalid sample, reversed clock or malformed history changes neither
// argument. A disabled stamp clears both. Commit only the winning lane state.
[[nodiscard]] bool wind_trend(OtWindHistory& state, const OtWindStamp& stamp,
                              const double (&wind_mps)[3], bool frame_gap,
                              OtWindTrend& report) noexcept;
[[nodiscard]] bool same_wind_trend(const OtWindTrend& a, const OtWindTrend& b) noexcept;
[[nodiscard]] bool valid_wind_trend(const OtWindTrend& report) noexcept;
} // namespace opentriplex
