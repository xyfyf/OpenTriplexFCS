// SPDX-License-Identifier: GPL-3.0-or-later
// Unit air-velocity projection at the measured attitude and tilt angles.
#pragma once
#include "ForceWindow.hpp"
#include "PropulsionAxes.hpp"

namespace opentriplex
{
struct AirPathSample {
    Attitude attitude{};
    NorthEastDown velocity_mps{}, wind_mps{};
    StationValues tilt_rad{}, previous_n{};
    std::optional<ThrustLimits> limits{};
    double axial_mps{}, mass_kg{}, wing_fraction{}, support_fraction{};
};

struct AirPathAuthority {
    OtPowerPath path{};
    StationValues direction{}; // per-motor air-path cosine
    ForceWindow window{};      // meaningful only for OT_PATH_POWER_USABLE
};

// Both endpoints are conditional on the upward support floor, actuator
// caps and one command step. Neither endpoint reserves a torque margin.
[[nodiscard]] std::optional<AirPathAuthority>
air_path_authority(const AirPathSample& sample) noexcept;
[[nodiscard]] bool valid_power_path(const OtPowerPath& path) noexcept;
[[nodiscard]] bool same_power_path(const OtPowerPath& a, const OtPowerPath& b) noexcept;

// Bridge used by the control law and publication checks. A zero support
// fraction keeps this optional constraint disabled.
[[nodiscard]] std::optional<OtPowerPath> power_path(const F11Sense& sample,
                                                    const F11Actuators& previous,
                                                    const F11ThrustLimits& limits,
                                                    double floor_fraction) noexcept;
} // namespace opentriplex
