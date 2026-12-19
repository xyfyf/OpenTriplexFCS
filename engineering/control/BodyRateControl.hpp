// SPDX-License-Identifier: GPL-3.0-or-later
// 三个输入通道共享上一次获选的调度权重，各自保留 PID 的测量和积分。
#pragma once
#include "RateSchedule.hpp"
#include "pilot11.h"

namespace opentriplex
{
struct RateReference {
    uint32_t frame{};
    unsigned flags{};
    bool hold_moments{};
    bool repeated_readback{};
    double roll_weight{}, pitch_weight{}, yaw_weight{};
    double roll_rad{}, pitch_rad{}, yaw_rad{};
    double roll_feed_rad_s{}, pitch_feed_rad_s{}, yaw_feed_rad_s{};
};

[[nodiscard]] RateReference rate_reference(const OtFlightRequest& request,
                                           const F11Action& action) noexcept;
[[nodiscard]] RateOperatingPoint rate_operating_point(const F11Sense& sample,
                                                      const RateReference& ref) noexcept;
[[nodiscard]] bool rate_setpoint(const F11Sense& sample, const RateReference& ref,
                                 const OtRateScheduleReport& schedule, OtRateTable& gains,
                                 OtAttitude& attitude) noexcept;

// rate has already been advanced to this frame with ot_rate_frame.
// Call close_rate_integral after allocation and again after the actual vote.
[[nodiscard]] bool body_rate_control(const F11Sense& sample, const RateReference& ref,
                                     const OtRateSchedule& schedule, const OtRateHistory& last,
                                     OtRate& rate, F11RateReport& report) noexcept;
} // namespace opentriplex
