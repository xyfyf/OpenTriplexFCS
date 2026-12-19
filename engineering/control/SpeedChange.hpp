// SPDX-License-Identifier: GPL-3.0-or-later
// 入弯前变速 / Longitudinal reference motion before a turn.
#pragma once
#include <optional>

namespace opentriplex
{
inline constexpr double speed_change_acceleration_mps2 = 1.2;
inline constexpr double speed_change_jerk_mps3 = .6;

// A reference at a legal speed can still be too close to the boundary
// to shed its acceleration. This is the speed at the fastest release.
[[nodiscard]] constexpr double released_speed(double speed, double acceleration) noexcept
{
    const double magnitude = acceleration < 0. ? -acceleration : acceleration;
    return speed + acceleration * magnitude / (2. * speed_change_jerk_mps3);
}

struct SpeedChange {
    double duration_s{}, distance_m{}; // Continuous time and forward travel.
    double peak_mps{}, minimum_mps{};  // Include any unavoidable excursion.
    double peak_acceleration_mps2{};   // Largest magnitude, including the initial value.
    // Acceleration ramps from the signed input to switch_acceleration_mps2,
    // stays there for steady_s, then returns to zero. Any phase may vanish.
    double ramp_s{}, steady_s{}, release_s{}, switch_acceleration_mps2{};
};

// Positive acceleration increases speed along the leg. Reject invalid
// inputs or a mandatory excursion outside [0, 150] m/s. Callers enforce
// narrower speed corridors using both extrema, before commanding the change.
// This ideal constant-jerk profile excludes capture quantization, sensor
// delays, tracking error and any lead distance needed to start rolling.
[[nodiscard]] std::optional<SpeedChange> speed_change(double from_mps, double acceleration_mps2,
                                                      double to_mps) noexcept;
} // namespace opentriplex
