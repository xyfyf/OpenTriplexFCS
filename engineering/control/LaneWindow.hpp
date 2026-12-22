// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "RecoveryGuard.hpp"

namespace opentriplex
{
// Synthetic completion time per FCC in common modular microseconds.
// Sampling remains synchronous. No timestamp rewriting or stale hold.
struct LaneTiming {
    FrameNumber frame{};
    Microseconds started_us{}, completed_us{};
    unsigned clock_domain{};
};

enum class WindowStatus { Invalid, MissedDeadline, SharedClock, ObservationRejected, Accepted };

struct WindowReport {
    WindowStatus status{};
    unsigned late{}, present{}, domains{};
    GuardReport guard{};
    [[nodiscard]] bool accepted() const noexcept { return status == WindowStatus::Accepted; }
};

class LaneWindow final
{
  public:
    [[nodiscard]] WindowReport accept(const SensorFrame& x,
            const std::array<LaneTiming,lane_count>& timing, const IndependentThrust& ref) noexcept;
  private:
    DriftGuard guard_{};
};
} // namespace opentriplex
