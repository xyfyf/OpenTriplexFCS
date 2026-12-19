// SPDX-License-Identifier: GPL-3.0-or-later
// 进弯前变速、连弯与出弯 / Speed scheduling across level fly-by turns.
#pragma once
#include "modes.h"
#include <optional>

namespace opentriplex
{
// SI units. The plan must be immutable output from ot_plan. The previous
// speed and acceleration are the last issued reference, not measured TAS.
struct TurnObservation {
    unsigned leg{};
    double progress_m{}, bearing_rad{}, along_mps{};
    double wind_north_mps{}, wind_east_mps{}, wind_down_mps{};
    double bank_rad{}, level_tas_floor_mps{};
    double previous_mps{}, previous_acceleration_mps2{};
    bool authorized{};
    // Only the current direction may still be rejoining an altitude.
    // Planned arcs use the level-flight floor, without vertical credit.
    double climb_mps{}, climb_acceleration_mps2{};
    bool rejoining{};
};

inline constexpr unsigned blocked_turn =
    OT_TURN_NO_SPEED | OT_TURN_ENTRY_SHORT | OT_TURN_EXIT_SHORT | OT_TURN_ENVELOPE;
[[nodiscard]] constexpr bool turn_blocked(const OtTurnReport& r) noexcept
{
    return (r.flags & blocked_turn) != 0;
}

// Empty optional means invalid inputs. Flags == 0 delegates to ordinary
// wind/selected modes. A blocked solution never requests zero airspeed.
[[nodiscard]] std::optional<OtTurnReport> schedule_turns(const OtPlan& plan,
                                                         const TurnObservation& sample) noexcept;

// Exact field comparison across the independently rebuilt order, without
// comparing the padding bytes of the shared C-compatible report.
[[nodiscard]] bool same_turn_report(const OtTurnReport& a, const OtTurnReport& b) noexcept;
} // namespace opentriplex
