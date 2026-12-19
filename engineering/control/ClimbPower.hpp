// SPDX-License-Identifier: GPL-3.0-or-later
// Positive-climb authority, before the measured total-energy guard.
#pragma once
#include "PowerEnvelope.hpp"
#include "AirPathPower.hpp"

namespace opentriplex
{
struct ClimbRequest {
    OtPowerPath path{};
    double mass_kg{}, density_kg_m3{}, bank_rad{}, wind_down_mps{};
    double tas_rate_mps2{}, requested_mps{};
};

// A negative maximum is reported explicitly. This component has no
// authority to create a descent, trade altitude for airspeed, or command
// a climb to dispose of a propulsion surplus.
[[nodiscard]] std::optional<OtClimbPower> limit_climb(const ClimbRequest& request) noexcept;
[[nodiscard]] bool valid_climb_power(const OtClimbPower& report) noexcept;
[[nodiscard]] bool at_climb_ceiling(const OtClimbPower& report, double feed_mps2) noexcept;
[[nodiscard]] bool same_climb_power(const OtClimbPower& a, const OtClimbPower& b) noexcept;
[[nodiscard]] bool power_governs_climb(unsigned mode, unsigned flags, double blend,
                                       bool overspeed_recovery) noexcept;
[[nodiscard]] bool review_climb_power(const F11Sense& sample, const F11Actuators& previous,
                                      const F11ThrustLimits& limits, double floor_fraction,
                                      unsigned mode, unsigned flags, double blend, double bank_rad,
                                      double tas_rate_mps2, const OtEnergyProtection& guard,
                                      const OtClimbPower& report) noexcept;
} // namespace opentriplex
