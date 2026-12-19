// SPDX-License-Identifier: GPL-3.0-or-later
// 受管控制链中的力矩余量。Floor values and measurements always belong to one lane.
#pragma once
#include "flight11.h"
#include <optional>

namespace opentriplex
{
struct MomentContext {
    F11Actuators previous{};
    F11ThrustLimits limits{};
    double support_fraction{};
    OtMomentFloor floor{};
};

[[nodiscard]] inline bool moment_short(const F11MomentReport& r) noexcept
{
    return (r.negative_mask | r.positive_mask | r.box.short_corners) != 0u;
}

[[nodiscard]] inline bool moment_blocked(const F11Action& action) noexcept
{
    return action.moment_hold || moment_short(action.moments);
}

[[nodiscard]] bool same_moments(const F11MomentReport& a, const F11MomentReport& b) noexcept;

// Return no value for invalid observations, bounds or publication.
// Missing support and an unverifiable optimum are explicit reports.
[[nodiscard]] std::optional<F11MomentReport> assess_moments(const F11Sense& sample,
                                                            const MomentContext& context,
                                                            const F11Actuators& command) noexcept;

[[nodiscard]] bool evaluate_moments(const F11Sense& sample, const F11Flight& flight,
                                    F11Action& action) noexcept;
[[nodiscard]] bool review_moments(const F11Sense& sample, const F11Flight& flight,
                                  const F11Action& action) noexcept;

// Growing the continuous fraction, acquiring wing mode, or increasing
// the nacelle angle all spend authority, even without a route crossing.
[[nodiscard]] bool advances_transfer(const OtWing& before, const OtWingCommand& after,
                                     double previous_tilt_rad, double issued_tilt_rad) noexcept;
} // namespace opentriplex
