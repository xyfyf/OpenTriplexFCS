// SPDX-License-Identifier: GPL-3.0-or-later
// Integration and independent checks for the fixed-wing yaw branch.
#pragma once
#include "SlipDamper.hpp"
#include "flight11.h"

namespace wing
{
[[nodiscard]] bool update_slip_control(OtWing& state, const OtWingInput& sample,
                                       OtWingCommand& command) noexcept;
[[nodiscard]] bool matches_slip_observation(const F11Sense& sample, const F11Flight& flight,
                                            const OtWingCommand& branch) noexcept;

struct SlipReview {
    uint32_t frame{};
    double heading_blend{}, lateral_mps2{}, acceleration_mps2{};
    unsigned flags{};
    bool flow_limited{}, corridor_held{}, repeated{};
    double wind_correction_rad_s{};
};

[[nodiscard]] bool review_slip(const F11Sense& sample, const F11Law& before,
                               const SlipReview& input, const OtSlipReport& report) noexcept;
} // namespace wing
