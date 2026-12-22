// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "ActuatorResponse.hpp"
#include <array>
#include <cstdint>

namespace opentriplex
{
enum class Configuration { TiltSix, LiftFourCruiseTwo, AssistedTilt };
constexpr bool tilting(Configuration c) noexcept
{
    return c == Configuration::TiltSix || c == Configuration::AssistedTilt;
}
enum class PitchStrategy { Immediate, AnticipateTravel };

// Propulsive forces along body X and minus Z, then net FRD moments
// including the existing aerodynamic model. No lateral force command.
struct Wrench {
    double forward_n{}, up_n{}, roll_nm{}, pitch_nm{}, yaw_nm{};
};

struct RecoverySample {
    uint32_t frame{};
    bool fresh{};
    F11Sense sense{};
    Wrench demand{};
    std::optional<double> return_tilt_rad{}; // absent keeps the entry command
    double assist_support{}; // lower measured/predicted local vertical fraction
};
struct RecoveryFrame {
    uint32_t frame{};
    std::array<RecoverySample, 3> lane{};
    F11ThrustLimits limits{};
};

// Additional pitch available in this tick by moving both tails together
// while keeping the selected differential yaw and rotor solution fixed.
struct PitchTravel {
    double nose_down_nm{}, nose_up_nm{};
};

struct RecoveryReview {
    Wrench measured_error{}, predicted_error{};
    PitchTravel reserve{};
    double support_fraction{};
    double steady_support_ceiling{}; // frozen wing and held tilt after motor spin-down
    unsigned short_axes{}; // bits: forward, up, roll, pitch, yaw
};

enum class PreviewStatus {
    InvalidInput, NoPair, NoAgreement, Unverified,
    SupportShortfall, Transient, Settled // only these three advance the experiment
};

struct RecoveryPreview {
    uint32_t frame{};
    unsigned voters{}, selected{}, consecutive{};
    double pitch_relief_nm{}; // selected lane versus its initial bounded solve
    double pitch_braking_nm{}; // immediate pitch change deferred to avoid predicted overshoot
    F11Actuators trial{}, predicted{}; // selected lane, simulation only
    std::array<RecoveryReview, 3> reviews{}; // only voters are populated
};

// One latched fault, or two cumulative motor losses for AssistedTilt. No output
// publication API. Transients advance only the research trajectory.
// Errors leave the last command and expected frame untouched.
class DynamicRecovery final
{
  public:
    [[nodiscard]] bool start(Configuration configuration, const F11Actuators& previous,
                             uint32_t frame, ActuatorResponse response = {},
                             PitchStrategy pitch = PitchStrategy::AnticipateTravel) noexcept;
    [[nodiscard]] PreviewStatus step(const RecoveryFrame& frame, RecoveryPreview& out) noexcept;

  private:
    Configuration configuration_{};
    PitchStrategy pitch_{};
    ActuatorResponse response_{};
    F11Actuators previous_{};
    uint32_t next_{};
    unsigned voters_{}, consecutive_{};
    F11Sense reference_{};
    bool active_{};
};
} // namespace opentriplex
