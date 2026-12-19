// SPDX-License-Identifier: GPL-3.0-or-later
// 航向交接 / Heading reference at the input to the attitude controller.
#pragma once
#include "flight11.h"

namespace opentriplex
{
inline constexpr double maximum_yaw_rate_rad_s = .11;

// Both offsets are relative to the same course. The wing rate is the
// complete coordinated rate, including its own turn and slip terms.
struct YawDemand {
    uint32_t frame{};
    double course_rad{}, course_rate_rad_s{};
    double rotor_crab_rad{}, rotor_crab_rate_rad_s{};
    double wing_offset_rad{}, wing_rate_rad_s{}, heading_blend{};
    double heading_limit_rad{}; // 0 or pi permits a full circle.
    bool fixed_heading{}, frame_gap{};
};

struct YawReference {
    double yaw_rad{}, rate_rad_s{};
    bool heading_limited{}, slew_limited{};
};

// Each candidate starts from the last publication. Commit only the
// winning history after voting. Invalid samples leave both arguments intact.
[[nodiscard]] bool yaw_reference(const YawDemand& demand, F11YawHistory& history,
                                 YawReference& output) noexcept;
} // namespace opentriplex
