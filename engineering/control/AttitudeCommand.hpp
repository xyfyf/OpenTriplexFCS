// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "wing.h"

namespace opentriplex
{
struct AttitudeTarget {
    uint32_t frame{};
    unsigned mode{}, protection{}, measured_protection{};
    double observed_roll_rad{}, observed_pitch_rad{};
    double roll_rad{}, pitch_rad{}, roll_rate_rad_s{};
};

// A previous reference is owned by the winning lane. Each candidate
// starts from that same origin, including a retry and a change of voter.
[[nodiscard]] bool attitude_command(const OtAttitudeLimits& limits,
                                    const OtAttitudeHistory& previous, const AttitudeTarget& target,
                                    OtAttitudeReport& result) noexcept;
[[nodiscard]] bool valid_attitude_history(const OtAttitudeHistory& history) noexcept;
[[nodiscard]] bool same_attitude_history(const OtAttitudeHistory& left,
                                         const OtAttitudeHistory& right) noexcept;
[[nodiscard]] bool same_attitude_report(const OtAttitudeReport& left,
                                        const OtAttitudeReport& right) noexcept;
} // namespace opentriplex
