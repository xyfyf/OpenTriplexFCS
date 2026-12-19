// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightComputer.hpp"
#include <array>

namespace opentriplex
{
// Quantities use the unit named on the corresponding TrackingLimits field.
// The rate allowance accounts for inter-lane sample skew, not command slew.
struct TrackingBand {
    Microseconds lag_us{};
    double tolerance{};
    double lane_tolerance{};
    double rate_per_s{};
};

// Hypotheses for the six-tilt research model. These tolerances, time
// windows and confirmation counts have no aircraft qualification evidence.
struct TrackingLimits {
    TrackingBand thrust_n{100000, 300., 80., 40000.};
    TrackingBand tilt_rad{240000, .025, .010, .70};
    TrackingBand surface_rad{100000, .040, .015, 2.50};
    unsigned confirmation_samples{4};
};

enum class TrackingStatus {
    Inactive,
    AwaitingPublication,
    WrongFrame,
    InvalidTime,
    InsufficientReadback,
    NoAgreement,
    AmbiguousAgreement,
    HistoryUnavailable,
    TrackingFailure,
    Accepted
};

inline constexpr unsigned tracked_axis_count = 2 * F11_STATIONS + F11_SURFACES;

struct TrackingReport {
    TrackingStatus status{TrackingStatus::Inactive};
    // Lane masks use bits 0,1,2. A usable set agrees as complete vectors.
    unsigned usable_lanes{}, fresh_lanes{}, stale_lanes{}, invalid_lanes{}, disagreement_lanes{};
    // Axis masks: thrust 0..5, nacelle tilt 6..11, surfaces 12..15.
    unsigned suspect_axes{}, failed_axes{};
    std::array<unsigned, tracked_axis_count> consecutive{};
    [[nodiscard]] bool accepted() const noexcept
    {
        return status == TrackingStatus::Accepted && failed_axes == 0;
    }
};

// Run inspect() on a tentative value copy. Only record() appends a new
// command. Commit that copy together with the accepted controller frame.
// The owner latches a rejected release. Never treat agreement as proof of
// motion, independent sensing, correct installation or aircraft safety.
class ActuatorMonitor final
{
  public:
    static constexpr Microseconds max_lag_us = 250000;

    // Previous is the assumed steady command before this clock epoch.
    [[nodiscard]] bool start(const TrackingLimits& limits, const Actuators& previous,
                             Microseconds initial_release_us) noexcept;
    [[nodiscard]] TrackingReport inspect(const MeasurementFrame& frame) noexcept;
    // Call once after acceptance with the actual publication timestamp
    // in [release_us, release_us + period_us). A release deadline can be
    // stricter than this consistency check and belongs to the caller.
    [[nodiscard]] bool record(const Actuators& published, Microseconds publication_us) noexcept;
    void reset() noexcept;

  private:
    struct TimedVector {
        Microseconds time_us{};
        Actuators value{};
    };
    struct Evidence {
        unsigned count{}, unused_lanes{};
        int direction{};
    };
    struct Outside {
        unsigned high{}, low{};
    };

    // At 200 Hz this covers max_lag_us + 10 ms readback age, release
    // jitter and the command active immediately before the window.
    static constexpr unsigned capacity = 64;
    [[nodiscard]] bool residuals(const AirframeFeedback& reading, Outside& outside) const noexcept;

    TrackingLimits limits_{};
    std::array<TimedVector, capacity> publications_{};
    std::array<TimedVector, lane_count> observations_{};
    std::array<Evidence, tracked_axis_count> evidence_{};
    unsigned head_{}, size_{}, seen_lanes_{};
    Microseconds expected_release_us_{}, pending_release_us_{};
    FrameNumber expected_frame_{};
    bool numbered_{}, pending_{};
};
} // namespace opentriplex
