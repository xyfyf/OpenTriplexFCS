// SPDX-License-Identifier: GPL-3.0-or-later
// 滚转和俯仰共用的一维参考指令 / Scalar roll and pitch reference.
#pragma once
#include "attitude_profile.h"

namespace opentriplex
{
struct AttitudeProfileRequest {
    // Position and slope at the end of the next 5 ms. A stationary
    // reference has zero slope. The slope is limited in each direction.
    double target_rad{}, target_rate_rad_s{};
    // Fixed angle limits. Apply any tighter operational constraint
    // to the target before calling, so a recovery can start outside it.
    double lower_rad{}, upper_rad{};
    double positive_rate_rad_s{}, negative_rate_rad_s{}; // both magnitudes
    double acceleration_rad_s2{};
    bool protect{}; // cancel the old trend and close directly on the target
};

// True commits a single update, including partial progress. False leaves
// state unchanged. Normal updates require an admissible, stoppable state.
// Protection can override acceleration, never angular travel or rate limits.
// Domain: unwrapped angles in [-pi, pi], rates up to 2*pi rad/s, positive
// limits from 1e-6 rad/s and acceleration in [1e-6, 1000] rad/s^2.
[[nodiscard]] bool step_attitude_profile(OtAttitudeProfile& state,
                                         const AttitudeProfileRequest& request) noexcept;
} // namespace opentriplex
