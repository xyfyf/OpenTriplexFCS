// SPDX-License-Identifier: GPL-3.0-or-later
// 滚转反向余量 / Local drift before the bank correction takes effect.
#pragma once
#include "TrackCapture.hpp"

namespace opentriplex
{
struct RollBudgetInput {
    double bank_rad{};             // measured right-wing-down angle, positive right
    double vertical_mps2{9.80665}; // upward demand after climb protection
    double wind_along_mps{};       // wind towards the mission path tangent
    double wind_across_mps{};      // wind towards the right of that tangent
    double roll_rate_rad_s{.30};   // assumed acquisition rate, at most the command slew
};

struct RollBudget {
    TrackCaptureReport capture{};
    double reverse_s{};       // time until acceleration no longer increases outward drift
    double establish_s{};     // additional time to establish full opposite bank
    double outward_mps2{};    // adverse component relative to the parallel arc
    double drift_mps{};       // closing speed at full correction, not an additional wind
    double delay_m{};         // distance charged before roll starts
    double roll_m{};          // distance charged during reversal and acquisition
    double wind_projection{}; // bank acceleration projected onto the path normal
};

// Express the wind in the mission tangent frame, including during a
// selected heading. The input ground velocity already contains the wind.
[[nodiscard]] RollBudgetInput roll_observation(double course_rad, double bank_rad,
                                               double vertical_mps2, double north_mps,
                                               double east_mps) noexcept;

// Evaluate both edges when bank can reverse the sign of measured drift.
// capture.response_m = delay_m + roll_m. capture.stopping_m follows that
// response. The roll slew is an assumption, not measured plant authority.
// This local calculation freezes curvature, along speed and air direction.
[[nodiscard]] RollBudget assess_roll_budget(const TrackCaptureInput& track,
                                            const RollBudgetInput& roll) noexcept;
} // namespace opentriplex
