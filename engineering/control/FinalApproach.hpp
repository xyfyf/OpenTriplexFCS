// SPDX-License-Identifier: GPL-3.0-or-later
// 返转减速 / Longitudinal stopping geometry for one final straight.
// This model constrains a speed reference. It cannot determine available
// thrust, obstacle clearance or the aircraft's actual stopping capability.
#pragma once
#include "route.h"
#include <optional>

namespace opentriplex
{
inline constexpr OtApproachLimits example_approach{
    .deceleration_mps2 = 1.2, .jerk_mps3 = .4, .response_s = .5, .speed_margin_mps = 4.};
inline constexpr double hover_capture_m = 1.;
inline constexpr unsigned approach_shortage_dwell = 20u; // 100 ms at the 200 Hz route rate

struct StoppingDistance {
    double increase_s{}, steady_s{}, release_s{}, peak_mps2{};
    double motion_m{}, response_m{}, total_m{};
};

// Input braking is a *positive* deceleration already present. The
// response allowance is a separate distance at the current speed.
// Return no result if releasing the current braking at maximum jerk
// would imply crossing zero speed before the release completes.
[[nodiscard]] std::optional<StoppingDistance> stopping_distance(const OtApproachLimits& limits,
                                                                double speed_mps,
                                                                double braking_mps2 = 0.) noexcept;

struct ApproachPoint {
    double along_mps{};   // measured ground velocity projected on the final leg
    double remaining_m{}; // signed distance to the planned endpoint
    double plan_speed_mps{};
    double elapsed_s{};         // zero at entry, then [.005,1], only .005 is consecutive
    bool early_brake{};         // a compatible peer has already reached its gate
    bool pause_braking{};       // release existing braking at the jerk limit, then coast
    bool pause_by_peer{};       // valid only in conjunction with pause_braking
    bool published_reference{}; // previous voted frame, independently of local sample age
};

// Updates only the longitudinal reference. The route owns lateral
// guidance, height, release of hover and emergency return. No allocation.
[[nodiscard]] bool update_approach(const OtApproachLimits& limits, const ApproachPoint& point,
                                   OtApproachState& state, OtApproachReport& report) noexcept;
[[nodiscard]] bool valid_approach(const OtApproachLimits& limits, double plan_speed_mps) noexcept;
// A negative margin consumes response allowance. UNREACHABLE requires a
// deficit against motion alone. An entry deficit restricts immediately,
// a later deficit requires consecutive observations. Recovery resets the
// counter without releasing an already latched restriction.
[[nodiscard]] bool valid_approach_report(const OtApproachReport& report) noexcept;
} // namespace opentriplex
