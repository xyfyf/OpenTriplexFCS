// SPDX-License-Identifier: GPL-3.0-or-later
// Internal bridge from the triplex pilot to route-aware speed guidance.
#pragma once
#include "TurnSchedule.hpp"
#include "flight11.h"
#include "pilot11.h"

namespace wing
{
[[nodiscard]] bool cruise_authority(const OtWing& wing, const F11Sense& sample) noexcept;
[[nodiscard]] double level_tas_floor(const F11Sense& sample) noexcept;
void inherit_director_reference(const F11Pilot& pilot, OtModeState& next) noexcept;

// Evaluate one lane with its own wind, bank and available airspeed.
// The route cursor remains geometric. Height can rejoin at a bounded rate.
[[nodiscard]] bool route_modes(const OtPlan& plan, OtModeState& state, const OtModeInput& data,
                               double level_tas, OtSetpoint& route,
                               OtModeReport& guidance) noexcept;

// Rebuild from a committed history and the actual geometry at publication.
// The plan remains the owner of the turn radii and planned ground speed.
struct TurnOrder {
    OtTurnReport turn{};
    double course_rad{}, height_m{}, climb_mps{}, climb_accel_mps2{};
    unsigned rejoining{};
};
[[nodiscard]] std::optional<TurnOrder> review_turn(const OtPlan& plan, const OtModeState& prior,
                                                   const F11Sense& sample, const OtWing& wing,
                                                   unsigned leg, double bank) noexcept;
} // namespace wing
