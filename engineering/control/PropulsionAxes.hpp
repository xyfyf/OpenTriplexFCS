// SPDX-License-Identifier: GPL-3.0-or-later
// 六站推力方向 / Independent nacelle axes in the ground-track frame.
#pragma once
#include "FlightInputs.hpp"
#include <optional>

namespace opentriplex
{
struct PropulsionAxes {
    StationValues along{}, right{}, up{}; // Signed direction cosines for each station.
};

struct ResolvedForce {
    double along_n{}, right_n{}, up_n{};
};

// Tilt runs from body up (0) to body forward (pi/2). Course is clockwise
// from north and may differ from the nose heading in a crosswind.
[[nodiscard]] std::optional<PropulsionAxes> propulsion_axes(const Attitude& attitude,
                                                            const StationValues& tilt_rad,
                                                            double course_rad) noexcept;

// Sum the six signed force vectors. A nose-down aircraft can produce
// negative local lift even when every station has non-negative thrust.
[[nodiscard]] std::optional<ResolvedForce> resolve_thrust(const PropulsionAxes& axes,
                                                          const StationValues& thrust_n) noexcept;
} // namespace opentriplex
