// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FaultIsolation.hpp"
#include "FlightEnvelope.hpp"
#include "RateRecovery.hpp"

namespace opentriplex
{
struct DiversionSite {
    double north_m{}, east_m{}, capture_height_m{};
    bool enabled{};
};

struct DiversionPlan {
    Aircraft aircraft{};
    DiversionSite home{}, alternate{};
    double reserve_kwh{}, target_tas_mps{};
    EnvelopeProfile envelope{example_envelope};
    double handoff_m{450.};
};

struct CruiseResources {
    FrameNumber frame{};
    double remaining_kwh{}, available_kw{}; // propulsion only
    StationValues winding_c{};
};

enum class CruiseDecision {
    Invalid, EnvelopeStop, InsufficientPower, ForcedLandingRequired,
    HandoffRequired, ReturnHome, Divert, ControlRejected
};

struct CruiseReport {
    CruiseDecision decision{CruiseDecision::Invalid};
    EnvelopeReport envelope{};
    PreviewStatus allocation{PreviewStatus::InvalidInput};
    RecoveryPreview preview{};
    double estimated_kwh{}, bank_limit_rad{}, minimum_tas_mps{}, thrust_ceiling_n{};
    unsigned derated_stations{};
    bool alternate_selected{};
    [[nodiscard]] bool has_trial() const noexcept
    {
        return decision == CruiseDecision::ReturnHome || decision == CruiseDecision::Divert;
    }
};

// Independent, six-tilt wing-borne research path. Stops before approach.
// No automatic handback or hardware publication. After a stop the caller
// may correct the same frame, never silently skip a rejected observation.
class EmergencyCruise final
{
  public:
    [[nodiscard]] bool start(const DiversionPlan& plan, const Actuators& last,
                             FrameNumber frame, Microseconds release) noexcept;
    [[nodiscard]] CruiseReport step(const SensorFrame& samples, const FaultEvidence& evidence,
                                    const CruiseResources& resources) noexcept;

  private:
    DiversionPlan plan_{};
    RateRecovery control_{};
    Actuators previous_{};
    FrameNumber next_{};
    Microseconds release_{};
    unsigned fault_{}, voters_{};
    CruiseDecision destination_{CruiseDecision::Invalid};
    bool active_{};
};
} // namespace opentriplex
