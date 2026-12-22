// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "ActuatorResponse.hpp"
#include "FlightInputs.hpp"

namespace opentriplex
{
enum class IsolationState { Invalid, Monitoring, Suspect, Confirmed, Ambiguous };
struct FaultEvidence {
    IsolationState state{IsolationState::Invalid};
    FrameNumber frame{};
    unsigned voters{}, suspect_axes{}, confirmed_axes{};
    unsigned motor_off{}, tilt_jam{}, surface_lock{};
    unsigned joint_motor_witnesses{}; // same lanes observed every confirmed loss
};

// No injection flags. Compare the last issued command's expected motion
// with two successive, synchronous measurements on each lane.
class FaultIsolation final
{
  public:
    [[nodiscard]] bool start(FrameNumber first, Microseconds release,
                             ActuatorResponse model = {}) noexcept;
    [[nodiscard]] FaultEvidence inspect(const SensorFrame& frame,
                                        const Actuators& last_issued) noexcept;
  private:
    struct Lane {
        F11Actuators measured{};
        std::array<unsigned, 16> evidence{};
        bool valid{};
    };
    std::array<Lane, lane_count> lanes_{};
    ActuatorResponse model_{};
    FrameNumber next_{};
    Microseconds release_{};
    unsigned latched_{}, witnesses_{};
    bool active_{};
};
} // namespace opentriplex
