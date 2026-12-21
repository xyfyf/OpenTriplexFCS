// SPDX-License-Identifier: GPL-3.0-or-later
// Single-fault research controller. Never submits a normal route publication.
#pragma once
#include "pilot11.h"

namespace opentriplex
{
enum class RecoveryStatus { Accepted, InvalidInput, NoFaultPair, NoAgreement, InsufficientAuthority };

struct RecoveryProposal {
    unsigned frame{}, voters{}, selected{}, motor_off{}, tilt_jam{};
    F11Action action{};
    double minimum_support{}; // worst predicted fraction of weight across supporting lanes
};

// The caller qualifies sample epochs and independently confirms fault masks.
// One instance per event. Loss of two agreeing channels ends the experiment.
class RecoveryController final
{
  public:
    [[nodiscard]] bool start(const F11Actuators& last, uint32_t frame) noexcept;
    [[nodiscard]] RecoveryStatus update(const F11PilotInput& frame, RecoveryProposal& out) noexcept;

  private:
    F11Actuators last_{};
    F11Law control_[3]{};
    F11Target hold_[3]{};
    uint32_t next_{};
    unsigned voters_{}, motor_{}, jam_{};
    unsigned layout_{};
    double mass_{}, cg_[3]{}, jam_angle_{};
    bool active_{};
};
} // namespace opentriplex
