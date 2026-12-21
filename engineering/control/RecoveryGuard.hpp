// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
// Separate tachometer-derived thrust proxy, not the actuator bus readback.
// Independence is an assumption to challenge in common-cause experiments.
struct IndependentThrust {
    FrameNumber frame{};
    Microseconds time_us{};
    StationValues newtons{};
};

enum class GuardStatus { Invalid, NoPair, Ambiguous, CommonDisagreement, Accepted };

struct GuardReport {
    GuardStatus status{GuardStatus::Invalid};
    unsigned usable{}, height_conflict{}, drive_conflict{}, suspect_stations{};
    [[nodiscard]] bool accepted() const noexcept { return status == GuardStatus::Accepted; }
};

// Check before advancing the command/response detector. One complete
// pair must agree across measurements. Never form a per-axis majority.
[[nodiscard]] GuardReport screen_recovery(const SensorFrame& samples,
                                           const IndependentThrust& reference) noexcept;

// Slow, signed innovations supplement the instantaneous pair checks.
// Start at the first observation. Rejected frames do not advance time.
class DriftGuard final
{
  public:
    [[nodiscard]] GuardReport inspect(const SensorFrame& x, const IndependentThrust& ref) noexcept;
  private:
    std::array<StationValues, lane_count> bias_{};
    FrameNumber next_{};
    Microseconds release_{};
    bool started_{};
};
} // namespace opentriplex
