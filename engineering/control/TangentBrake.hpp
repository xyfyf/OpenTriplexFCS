// SPDX-License-Identifier: GPL-3.0-or-later
// 切线返转 / Clocked braking with a rotor-support interlock.
#pragma once
#include "route.h"

namespace opentriplex
{
inline constexpr double tangent_jerk_mps3 = .6;
inline constexpr unsigned tangent_shortage_dwell = 20u; // 100 ms at 200 Hz

struct TangentPoint {
    OtBrake nominal{};          // original clock profile, including its fixed endpoint
    double along_mps{};         // measured velocity along the braking line
    double horizontal_mps{};    // full horizontal speed for capture
    double remaining_m{};       // signed distance to the original stopping point
    unsigned elapsed_frames{};  // zero on capture of the initial reference
    unsigned pause_braking{};   // 1 local support guard, 2 compatible peer
    bool holding{};             // previously committed HOLD
    bool defer_hold{};          // peer not yet slow enough
    bool published_reference{}; // one jerk step even after a local sample gap
};

// Re-evaluate from the previous publication. A pause spends a bounded
// amount of jerk releasing any signed acceleration. Once reshaped, the
// original clock cannot skip ahead when the support guard clears.
[[nodiscard]] bool update_tangent_brake(const TangentPoint& point, OtTangentState& state,
                                        OtTangentReport& report) noexcept;
[[nodiscard]] bool valid_tangent_report(const OtTangentReport& report) noexcept;
} // namespace opentriplex
