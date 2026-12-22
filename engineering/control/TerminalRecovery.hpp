// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "EmergencyCruise.hpp"
#include "FinalApproach.hpp"
#include "ThermalNetwork.hpp"
#include "LiftAssist.hpp"

namespace opentriplex
{
struct RecoveryProfile {
    Configuration type{Configuration::TiltSix};
    std::array<double, 3> inertia{4800., 6200., 8700.}, gains{10., 10., 3.2};
    ActuatorResponse actuators{};
    ThermalProfile thermal{};
    OtApproachLimits stop{.85, .4, .5, 4.};
    double return_rate{.28}, sink_mps{1.3}, flare_mps{.28}, climb_mps{1.2};
    [[nodiscard]] bool valid() const noexcept;
};

inline constexpr RecoveryProfile six_tilt{};
inline constexpr RecoveryProfile assisted_tilt{.type = Configuration::AssistedTilt};
inline constexpr RecoveryProfile lift_cruise{
    .type = Configuration::LiftFourCruiseTwo, .gains = {8., 9., 4.},
    .actuators = {.thrust_tau = .060, .surface_tau = .065},
    .thermal = {.maximum_kw = 2000.}, .stop = {.75, .35, .7, 4.},
    .return_rate = 0., .sink_mps = 1., .flare_mps = .22, .climb_mps = 1.};

struct LandingPlan {
    Aircraft aircraft{};
    double north_m{}, east_m{}, approach_height_m{}, reserve_kwh{};
    RecoveryProfile profile{};
};

struct ForcedSite {
    unsigned index{};
    double distance_m{}, budget_kwh{};
};

// Aligned, pre-surveyed sites only. No terrain search. The time
// allowance is a screening estimate, not a guarantee of reachability.
[[nodiscard]] std::optional<ForcedSite>
select_forced_site(const LandingPlan& approach, const F11Sense& sample,
                   const std::array<DiversionSite, 3>& sites, double remaining_kwh) noexcept;

struct PadObservation {
    FrameNumber frame{};
    bool clear{}, abort{}, forced{};
    unsigned weight_on_wheels{}; // three independent contact indications
};

enum class TerminalPhase { Approach, Capture, Descent, Flare, GoAround, EscapeHold, Unload, Rest };
enum class TerminalStop {
    Invalid, MultipleFaults, CommonBias, NoHoverTrim, TooLate, OutsideEnvelope,
    Power, NoAgreement, UnsafeContact, PadBlocked, None
};

struct TerminalReport {
    TerminalStop stop{TerminalStop::Invalid};
    TerminalPhase phase{};
    bool forced{};
    double required_distance_m{}, required_station_n{};
    PreviewStatus allocation{PreviewStatus::InvalidInput};
    RecoveryPreview preview{};
    double assist_command_n{};
    unsigned isolated_motors{};
    [[nodiscard]] bool has_trial() const noexcept { return stop == TerminalStop::None; }
};

// Flat, surveyed pad at local down = 0. The abort path arrests descent
// and climbs to an airborne hold. No automatic retry or hardware output.
class TerminalRecovery final
{
  public:
    [[nodiscard]] bool start(const LandingPlan& plan, const Actuators& previous,
                             FrameNumber first, Microseconds release) noexcept;
    [[nodiscard]] TerminalReport step(const SensorFrame& frame, const FaultEvidence& evidence,
                                      const ThermalReport& thermal, PadObservation pad,
                                      std::optional<AssistFeedback> assist = {}) noexcept;

  private:
    LandingPlan plan_{};
    Actuators previous_{};
    RateRecovery control_{};
    TerminalPhase phase_{};
    FrameNumber next_{};
    Microseconds release_{};
    unsigned motor_{}, voters_{}, dwell_{};
    double required_n_{}, escape_height_{};
    double assist_command_{}, trim_kw_{};
    double descent_reference_{};
    std::array<double, 3> acceleration_{};
    struct VerticalEstimate { double down{}, velocity{}; };
    std::array<VerticalEstimate, 3> vertical_{};
    bool active_{}, forced_{};
};
} // namespace opentriplex
