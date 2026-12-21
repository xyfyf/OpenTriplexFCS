// SPDX-License-Identifier: GPL-3.0-or-later
// Single-fault research controller. Never submits a normal route publication.
#pragma once
#include "pilot11.h"
#include <array>
#include <optional>

namespace opentriplex
{
enum class RecoveryStatus { Accepted, InvalidInput, NoFaultPair, NoAgreement, InsufficientAuthority };

struct RecoveryProposal {
    unsigned frame{}, voters{}, selected{}, motor_off{}, tilt_jam{};
    F11Action action{};
    double minimum_support{}; // worst predicted fraction of weight across supporting lanes
    double peak_fraction{};   // largest normalized residual after reconstructing the common command
};

// Diagnostics are separate from the proposal. They may describe rejected
// local solves, and never grant permission to reuse an earlier proposal.
struct RecoveryDiagnostics {
    unsigned solved_lanes{}, limited_axes{}; // bits 0..3 collective, roll, pitch, yaw
    std::array<double, 4> worst_abs_residual{}; // N, N m, N m, N m
    // Capture the original fallback request even on insufficient authority.
    // Only solved_lanes are populated. First component is scalar thrust.
    std::array<std::array<double, 4>, 3> demand{};
};

// Offline, independent one-tick counterfactuals. A set bit requires the
// original voters to agree after removing that station. Never a flight permit.
struct MotorLossSurvey {
    unsigned accepted_mask{};
    std::array<RecoveryStatus, F11_STATIONS> status{};
    std::array<RecoveryDiagnostics, F11_STATIONS> diagnostics{};
    double peak_fraction{}; // worst voter and axis among accepted cases
};
struct ReserveTrim {
    OtCruiseSplit split{};
    F11Actuators reference{};
    MotorLossSurvey survey{};
    unsigned evaluated{};
};

[[nodiscard]] std::optional<MotorLossSurvey>
survey_motor_losses(const F11PilotInput& healthy, const F11Actuators& previous) noexcept;

// Search symmetric horizontal trims at constant total thrust and moments.
// The reference is a steady target, never an immediate actuator command.
[[nodiscard]] std::optional<ReserveTrim>
find_reserve_trim(const F11PilotInput& healthy, const F11Actuators& previous) noexcept;

// The caller qualifies sample epochs and independently confirms fault masks.
// One instance per event. Loss of two agreeing channels ends the experiment.
class RecoveryController final
{
  public:
    [[nodiscard]] bool start(const F11Actuators& last, uint32_t frame) noexcept;
    [[nodiscard]] RecoveryStatus update(const F11PilotInput& frame, RecoveryProposal& out,
                                        RecoveryDiagnostics *diagnostics = nullptr) noexcept;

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
