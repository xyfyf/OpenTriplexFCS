// SPDX-License-Identifier: GPL-3.0-or-later
// Optional host-side publication supervisor for the sensor-to-command path.
// Both time readings and explicit authorization originate outside this library.
#pragma once
#include "ActuatorMonitor.hpp"
#include "CruiseReview.hpp"
#include "FlightComputer.hpp"
#include "PowerBudget.hpp"
#include <cstdint>
#include <optional>

namespace opentriplex
{

enum class ExecutivePhase { Idle, Aligned, Collecting, Pending, Inhibited };
enum class Activation {
    Ready,
    NotAligned,
    InvalidEpoch,
    InvalidPower,
    InvalidMonitor,
    ControllerRejected,
    CruiseRestricted
};
enum class ReleaseStatus {
    Inactive,
    Collecting,
    Prepared,
    Pending,
    WrongFrame,
    OutsideSampleWindow,
    NoTrackingAgreement,
    TrackingFailure,
    ControlRefused,
    InvalidProposal,
    WrongTicket,
    TooEarly,
    PermitTime,
    PermissionDenied,
    Deadline,
    PowerRefused,
    MonitorRefused,
    Inhibited,
    Published,
    ClockReversed,
    StaleData,
    MissingPreview,
    InvalidPreview,
    PowerPlanningRefused,
    PowerEnvelopeChanged
};

// This identifier binds a permit to one prepared frame. It is not an
// authentication mechanism. The boot epoch must progress across restarts.
struct ReleaseTicket {
    std::uint32_t epoch{};
    FrameNumber frame{};
    bool operator==(const ReleaseTicket&) const = default;
};

struct ExecutiveConfig {
    std::uint32_t epoch{};
    FrameNumber first_frame{};
    Microseconds first_release_us{};
    TrackingLimits tracking{};
    PowerConfiguration power{};
    // If supplied, require a consistent cruise solution before activation.
    std::optional<CruiseConditions> cruise{};
    // If enabled, never fall back to an unconstrained solve after a
    // missing or stale preview. Final power admission is unconditional.
    bool require_power_preview{};
};

struct PowerPreview {
    ReleaseTicket ticket{};
    Microseconds sampled_us{};
    PowerAvailability supply{};
};

struct ReleasePermit {
    ReleaseTicket ticket{};
    Microseconds issued_us{};
    bool authorized{};
    unsigned permitted_lanes{};
    PowerAvailability supply{};
};

struct Preparation {
    ReleaseStatus status{ReleaseStatus::Inactive};
    ReleaseTicket ticket{};
    ComputerReport computer{};
    TrackingReport tracking{};
    PowerPlan plan{};
    [[nodiscard]] bool ready() const noexcept { return status == ReleaseStatus::Prepared; }
};

struct ReleaseReport {
    ReleaseStatus status{ReleaseStatus::Inactive};
    PowerReport power{};
    unsigned expired_lanes{};
    // Separate from the actual demand ledger. This report describes
    // the simultaneous upper corner used by the tilt scheduler.
    PowerReport envelope{};
    [[nodiscard]] bool published() const noexcept { return status == ReleaseStatus::Published; }
};

struct Publication {
    ReleaseTicket ticket{};
    Microseconds time_us{};
    FlightOutput flight{};
};

// Single-owner, nonblocking logical executive. All clocks use the same
// wrapping 32-bit microsecond domain. Calls must be serialized. It never
// drives a device or substitutes a stale vector after loss of permission.
class FlightExecutive final
{
  public:
    static constexpr Microseconds opens_us = 3200;
    static constexpr Microseconds closes_us = 3500; // exclusive
    static constexpr Microseconds maximum_permit_age_us = 200;
    static constexpr Microseconds maximum_preview_age_us = 1000;
    static constexpr Microseconds period_us = FlightController::period_us;

    FlightExecutive() = default;
    FlightExecutive(const FlightExecutive&) = delete;
    FlightExecutive& operator=(const FlightExecutive&) = delete;

    [[nodiscard]] bool align(const Alignments& initial) noexcept;
    [[nodiscard]] bool prime(Microseconds release_us, const LaneMeasurements& measurements,
                             LaneReports& reports) noexcept;
    [[nodiscard]] Activation start(const ExecutiveConfig& config, const Aircraft& aircraft,
                                   const FlightPlan& route, const Actuators& previous) noexcept;
    [[nodiscard]] bool realign(unsigned lane, const Alignment& initial) noexcept;

    // prepare never returns actuator demands. publish is the sole commit
    // point and writes the caller's output only on Published.
    [[nodiscard]] Preparation
    prepare(const MeasurementFrame& measurements,
            const std::optional<PowerPreview>& preview = std::nullopt) noexcept;
    [[nodiscard]] ReleaseReport publish(const ReleasePermit& permit, Microseconds now_us,
                                        Publication& output) noexcept;
    [[nodiscard]] ReleaseStatus check_deadline(Microseconds now_us) noexcept;
    [[nodiscard]] ExecutivePhase phase() const noexcept { return phase_; }
    [[nodiscard]] ReleaseStatus fault() const noexcept { return fault_; }
    [[nodiscard]] FrameNumber expected_frame() const noexcept { return computer_.expected_frame(); }
    [[nodiscard]] const EkfState *estimate(unsigned lane) const noexcept;
    [[nodiscard]] const ZoneValues& credit_kj() const noexcept { return power_.credit_kj(); }
    [[nodiscard]] const CruiseReview& cruise_review() const noexcept { return cruise_; }
    // External lifecycle action only. Retain the last epoch as a restart
    // guard. Starting a new session needs new alignment and a newer epoch.
    void stop() noexcept;

  private:
    [[nodiscard]] ReleaseStatus inhibit(ReleaseStatus cause) noexcept;
    [[nodiscard]] bool valid_proposal() const noexcept;

    FlightComputer computer_{};
    ActuatorMonitor committed_monitor_{}, tentative_monitor_{};
    PowerBudget power_{};
    CruiseReview cruise_{};
    SensorFrame estimates_{};
    FlightOutput candidate_{};
    Actuators previous_{};
    ReleaseTicket pending_{};
    std::optional<PowerPreview> preview_{};
    bool require_preview_{};
    std::uint32_t last_epoch_{};
    Microseconds nominal_us_{}, last_clock_us_{};
    std::array<Microseconds, lane_count> remaining_age_us_{};
    ExecutivePhase phase_{ExecutivePhase::Idle};
    ReleaseStatus fault_{ReleaseStatus::Inactive};
};

} // namespace opentriplex
