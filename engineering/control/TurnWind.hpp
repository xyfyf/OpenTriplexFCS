// SPDX-License-Identifier: GPL-3.0-or-later
// 有限圆弧速度约束 / One steady ground speed over a directed arc.
#pragma once
#include "WindTriangle.hpp"

namespace opentriplex
{
struct TurnWindRequest {
    // bearing_rad is the first tangent. min_tas_mps includes the
    // projection and speed margin for level flight, with no bank factor.
    WindRequest wind{};
    double radius_m{};  // Signed as in OtPath, positive clockwise. Magnitude 50..50000 m.
    double sweep_rad{}; // [0, 2*pi]. Zero retains the exit tangent and roll-out budget.
    double preview_half_width_m{}; // Fixed plan width of the raised-cosine kernel.
    double actual_bank_rad{};      // [-pi, pi]. Already achieved bank affects the TAS floor.
    // Planned limits may tighten the defaults, including to zero.
    double max_lateral_mps2{1.25}, max_bank_rad{.24}, max_roll_rate_rad_s{.12};
};

// The low seven bits of flags have the meaning defined by WindLimit.
// TurnLoad identifies an otherwise sufficient level-flight airspeed.
enum class TurnWindLimit : unsigned {
    TurnLoad = 128u,
    Bank = 256u,
    RollRate = 512u,
    Lateral = 1024u
};

struct TurnWindSolution {
    WindStatus status{WindStatus::Invalid};
    unsigned flags{};
    // Tangents controlling the two TAS bounds and the minimum speed
    // required for crab. They need not be the entry or exit tangent.
    double min_tas_bearing_rad{}, max_tas_bearing_rad{}, crab_limit_bearing_rad{};

    // The following fields are populated only for a feasible interval.
    double min_ground_mps{}, max_ground_mps{}, ground_mps{};
    double min_tas_mps{}, max_tas_mps{}, floor_tas_mps{};
    // Lateral acceleration and bank are right-positive. The roll-rate
    // bound is unsigned and applies at both entry and exit.
    double load_factor{}, lateral_mps2{}, bank_rad{}, roll_rate_bound_rad_s{};

    [[nodiscard]] constexpr bool feasible() const noexcept
    {
        return status == WindStatus::Exact || status == WindStatus::Adjusted;
    }
    [[nodiscard]] constexpr bool has(WindLimit limit) const noexcept
    {
        return (flags & static_cast<unsigned>(limit)) != 0u;
    }
    [[nodiscard]] constexpr bool has(TurnWindLimit limit) const noexcept
    {
        return (flags & static_cast<unsigned>(limit)) != 0u;
    }
};

// Uniform wind and constant speed through an isolated turn. A caller
// must budget speed changes before roll-in and account for neighbouring
// turns whose preview windows overlap. No actuator or power prediction.
[[nodiscard]] TurnWindSolution solve_turn_wind(const TurnWindRequest& request) noexcept;
} // namespace opentriplex
