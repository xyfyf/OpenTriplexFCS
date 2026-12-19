// SPDX-License-Identifier: GPL-3.0-or-later
// 垂直航迹重定时 / Re-time a spatial height profile with the commanded
// along-path velocity and tangential acceleration. Positive climb is up.
#pragma once
#include "route.h"

namespace opentriplex
{
enum class VerticalLimit : unsigned {
    Active = 1u,
    InitialLevel = 2u, // at or before climb_start
    FinalLevel = 4u,   // at or after climb_end
    ClimbRate = 8u,
    Acceleration = 16u,
    NoSpeedInterval = 32u,
    NoAccelerationInterval = 64u
};

struct VerticalPathReport {
    unsigned flags{};
    double initial_height_m{}, final_height_m{}, start_m{}, end_m{};
    double along_m{}, speed_mps{}, acceleration_mps2{};
    double height_m{}, slope{}, curvature_per_m{}; // h, dh/ds, d²h/ds²
    double climb_mps{}, climb_accel_mps2{};

    // Independent slices, not a rectangle. Each interval holds the
    // other input fixed. A lower bound above its upper bound means
    // that changing only this input cannot resolve the violation.
    double min_speed_mps{}, max_speed_mps{};
    double min_accel_mps2{}, max_accel_mps2{};

    [[nodiscard]] constexpr bool has(VerticalLimit flag) const noexcept
    {
        return (flags & static_cast<unsigned>(flag)) != 0u;
    }
    [[nodiscard]] constexpr bool within_limits() const noexcept
    {
        return has(VerticalLimit::Active) && !(flags & ~7u);
    }
    constexpr bool operator==(const VerticalPathReport&) const noexcept = default;
};

// s is horizontal distance along the plan's line or circular arc. The
// caller supplies ds/dt in [0,80] m/s and d²s/dt² in [-3,3] m/s².
// Invalid geometry or input leaves out unchanged. A valid calculation
// reports the unclipped demand even when it exceeds 2 m/s or 0.5 m/s².
[[nodiscard]] bool vertical_path(const OtLeg& leg, double along_m, double speed_mps,
                                 double acceleration_mps2, VerticalPathReport& out) noexcept;

// Recompute every derived field from the embedded inputs. The all-zero
// inactive record is valid. Check the inputs against the active plan
// separately when authorizing a command.
[[nodiscard]] bool valid_vertical_path_report(const VerticalPathReport& report) noexcept;

// Whole-profile conservative ceiling in m/s for |d²s/dt²| <= the given
// bound. Returns -1 for invalid input and 0 if no positive speed can be
// guaranteed. This does not check aerodynamic or actuator limits.
[[nodiscard]] double vertical_speed_ceiling(const OtLeg& leg, double max_abs_accel_mps2) noexcept;
} // namespace opentriplex
