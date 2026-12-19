// SPDX-License-Identifier: GPL-3.0-or-later
// 固定翼风三角 / Instantaneous track feasibility at a specified climb rate.
#pragma once

namespace opentriplex
{
// Angles clockwise from north. Wind points *towards* its destination.
// Positive climb opposes NED down. Limits may tighten the nominal envelope.
struct WindRequest {
    double bearing_rad{};
    double wind_north_mps{}, wind_east_mps{}, wind_down_mps{};
    double climb_mps{}, ground_mps{};
    double min_ground_mps{40.}, max_ground_mps{75.};
    double min_tas_mps{}, max_tas_mps{77.};
    double max_crab_rad{.34}, min_forward_mps{5.};
};

enum class WindStatus { Invalid, Unreachable, Adjusted, Exact };

// Flags describe the original request. NoSpeedInterval also means that
// changing speed alone cannot maintain the requested ground direction.
enum class WindLimit : unsigned {
    LowGround = 1u,
    HighGround = 2u,
    Forward = 4u,
    Drift = 8u,
    LowAirspeed = 16u,
    HighAirspeed = 32u,
    NoSpeedInterval = 64u
};

struct WindSolution {
    WindStatus status{WindStatus::Invalid};
    unsigned flags{};
    double along_mps{}, cross_mps{}; // wind relative to track, right positive
    double vertical_mps{};           // air velocity, up positive
    double requested_tas_mps{};

    // Valid only if feasible(). The suggested ground speed is the closest
    // point in the closed interval, not a slew-limited flight command.
    double min_ground_mps{}, max_ground_mps{}, ground_mps{};
    double horizontal_air_mps{}, tas_mps{}, crab_rad{}, heading_rad{};

    [[nodiscard]] constexpr bool feasible() const noexcept
    {
        return status == WindStatus::Exact || status == WindStatus::Adjusted;
    }
    [[nodiscard]] constexpr bool has(WindLimit limit) const noexcept
    {
        return (flags & static_cast<unsigned>(limit)) != 0;
    }
};

// This kinematic test does not assess lift, turn load, propulsion or
// reachability in the remaining distance. Set the TAS floor upstream.
[[nodiscard]] WindSolution solve_wind_triangle(const WindRequest& request) noexcept;
} // namespace opentriplex
