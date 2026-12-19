// SPDX-License-Identifier: GPL-3.0-or-later
// 航迹截获余量 / Local cross-track drift arrest, one independent lane.
#pragma once

namespace opentriplex
{
// Coordinates in the measured path tangent frame, right positive.
// Use geometric curvature here, not a roll feed-forward preview.
struct TrackCaptureInput {
    double error_m{}, along_mps{}, across_mps{}, curvature_per_m{};
    double lateral_limit_mps2{}; // symmetric limit after climb and lift reservations
    double half_width_m{};       // distance from centreline to either boundary
    double response_s{};         // delay before corrective acceleration is available
};

enum class CaptureStatus {
    Invalid,
    Clear,      // no transverse drift
    Recovering, // closing the centreline, room to stop on the other side
    Correcting, // drifting away, room to arrest it
    Restricted
};

enum class CaptureLimit : unsigned {
    Outside = 1u,     // measured position already beyond either boundary
    NonForward = 2u,  // forward fixed-wing guidance not established
    TurnLimit = 4u,   // unable to sustain the current parallel arc
    NoAuthority = 8u, // no remaining acceleration away from the closing edge
    Response = 16u,   // delay alone consumes all remaining room
    InsufficientRoom = 32u,
    Capped = 64u, // at least one requirement is unbounded or off scale
    SingularGeometry = 128u
};

struct TrackCaptureReport {
    CaptureStatus status{CaptureStatus::Invalid};
    unsigned flags{};
    double outward_mps{};    // zero while returning towards the centreline
    double edge_sign{};      // +1 right, -1 left. Inbound drift closes the opposite edge.
    double turn_mps2{};      // signed normal acceleration to maintain this offset
    double available_mps2{}; // magnitude available to arrest drift relative to that arc
    double response_m{}, stopping_m{}, margin_m{};
    double max_closing_mps{}; // largest speed towards this edge allowing delay and stop
    double required_mps2{};   // minimum relative acceleration magnitude for containment
    double correction_mps2{}; // its signed value, before clipping
    double lateral_mps2{};    // turn + correction, clipped to the total lateral limit

    [[nodiscard]] constexpr bool restricted() const noexcept
    {
        return status == CaptureStatus::Invalid || status == CaptureStatus::Restricted;
    }
    [[nodiscard]] constexpr bool has(CaptureLimit limit) const noexcept
    {
        return (flags & static_cast<unsigned>(limit)) != 0;
    }
};

// Keep output finite even with zero authority or no time left. Capped
// means the displayed value is a lower bound, not an attainable demand.
inline constexpr double capture_distance_cap_m = 1.e6;
inline constexpr double capture_accel_cap_mps2 = 1.e6;

// Instantaneous, constant-speed local bound. No credit for future speed
// reduction, changed wind, or additional roll authority. The acceleration
// is a one-sided containment constraint, not a centreline tracking law.
[[nodiscard]] TrackCaptureReport assess_track_capture(const TrackCaptureInput& input) noexcept;
} // namespace opentriplex
