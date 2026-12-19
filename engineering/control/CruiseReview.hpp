// SPDX-License-Identifier: GPL-3.0-or-later
// Preflight checks for the wing-borne portions of a local plan. No
// trajectory integration, vehicle state, motor model or command output.
#pragma once
#include "FlightController.hpp"
#include <array>

namespace opentriplex
{
struct CruiseConditions {
    NorthEastDown wind_mps{};
    double density_kg_m3{};
    // Assumed lower bound on axial airspeed / horizontal airspeed.
    double axial_fraction{.97};
};

enum class ReviewStatus {
    NotRequested,
    InvalidConditions,
    InvalidGeometry,
    Restricted,
    WithinLimits
};
enum class CruiseLimit : unsigned {
    LowLift = 1u,
    Airspeed = 2u,
    Drift = 4u,
    ReverseFlow = 8u,
    NoSpeedInterval = 16u
};

struct LegReview {
    unsigned flags{};
    double min_along_wind_mps{}, max_along_wind_mps{};
    double min_horizontal_air_mps{}, peak_tas_mps{};
    double peak_climb_mps{}, peak_vertical_accel_mps2{}, turn_accel_mps2{};
    double min_lift_ratio{}, required_ground_for_drift_mps{};
    // Conservative intersection on this compiled geometry, including
    // its fixed climb and brake gates. Recompile after any speed change.
    double min_ground_mps{}, max_ground_mps{};
    [[nodiscard]] bool has(CruiseLimit limit) const noexcept
    {
        return (flags & static_cast<unsigned>(limit)) != 0u;
    }
};

struct CruiseReview {
    ReviewStatus status{ReviewStatus::NotRequested};
    unsigned geometry_error{}, count{}, restricted_legs{};
    std::array<LegReview, OT_MAX_LEGS> legs{};
    [[nodiscard]] bool accepted() const noexcept { return status == ReviewStatus::WithinLimits; }
};

// Check a constant wind vector over every traversed course of each arc.
// This cannot clear a takeoff, transition, approach, obstacle or landing.
[[nodiscard]] CruiseReview review_cruise(const Aircraft& aircraft, const FlightPlan& route,
                                         const CruiseConditions& conditions) noexcept;
} // namespace opentriplex
