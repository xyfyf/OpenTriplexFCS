// SPDX-License-Identifier: GPL-3.0-or-later
// 时变风引起的轴向空速变化与航向前馈 / Instantaneous wind-rate terms.
#pragma once
#include <array>
#include <optional>

namespace opentriplex
{
struct WindMotion {
    // Time derivative of wind encountered by the aircraft, in fixed
    // north, east, down axes. This is already a rate, not a sample delta.
    std::array<double, 3> wind_rate_mps2{};
    double bank_rad{}, pitch_rad{}, heading_rad{}; // clockwise heading, positive nose-up pitch
    double wind_n_mps{}, wind_e_mps{}, ground_n_mps{}, ground_e_mps{};
    // Components of ground acceleration in the measured horizontal
    // ground-track frame. Lateral is positive right, longitudinal forward.
    double lateral_mps2{}, longitudinal_mps2{};
};

struct WindKinematics {
    double axial_rate_mps2{}; // wind contribution alone at fixed attitude and ground velocity
    double base_yaw_rad_s{};  // coordinated rate with wind held constant
    double yaw_correction_rad_s{}, yaw_rate_rad_s{}; // bounded increment and corrected total
};

// Project the inertial derivative before a bank demand is available.
[[nodiscard]] std::optional<double> axial_wind_rate(const std::array<double, 3>& rate_mps2,
                                                    double pitch_rad, double heading_rad) noexcept;

// The axial derivative remains a measurement even without a usable track.
// Only the yaw correction fades at low speed and stops in hover or reverse
// flow. The owner supplies freshness, flight-mode gating and temporal slew.
[[nodiscard]] std::optional<WindKinematics> wind_kinematics(const WindMotion& motion) noexcept;
} // namespace opentriplex
