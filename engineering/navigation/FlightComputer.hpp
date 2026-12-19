// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "NavigationLane.hpp"

namespace opentriplex
{

using LaneMeasurements = std::array<LaneObservations, lane_count>;
using LaneReports = std::array<NavigationReport, lane_count>;
using Alignments = std::array<Alignment, lane_count>;

struct MeasurementFrame {
    FrameNumber number{};
    Microseconds release_us{};
    LaneMeasurements lanes{};
    SelectedModes selection{};
    bool request_return{};
    RotorCommand rotor{};
};

struct ComputerReport {
    Decision control{};
    LaneReports navigation{};
    unsigned ready_mask{};
    [[nodiscard]] bool accepted() const noexcept { return control.accepted(); }
};

// Sensor-to-actuator orchestration for three logical lanes. Keep this
// object in persistent storage, outside the cyclic task's stack. The
// caller owns transport, timing, independent feedback and loss-of-vote
// handling. Software copies in one address space do not isolate faults.
class FlightComputer final
{
  public:
    FlightComputer() = default;
    FlightComputer(const FlightComputer&) = delete;
    FlightComputer& operator=(const FlightComputer&) = delete;

    [[nodiscard]] bool align(const Alignments& initial) noexcept;
    // Prime slower instruments without advancing a route or producing
    // any actuator output. Only available before start().
    [[nodiscard]] bool prime(Microseconds release_us, const LaneMeasurements& samples,
                             LaneReports& reports) noexcept;
    [[nodiscard]] StartStatus start(const Aircraft& aircraft, const FlightPlan& route,
                                    const Actuators& previous, FrameNumber first_frame,
                                    Microseconds first_release_us) noexcept;
    [[nodiscard]] ComputerReport update(const MeasurementFrame& frame,
                                        FlightOutput& output) noexcept;

    // Explicit external alignment after prolonged loss of an IMU. Only a
    // previously isolated lane can restart. Voting probation still applies.
    [[nodiscard]] bool realign(unsigned lane, const Alignment& initial) noexcept;
    [[nodiscard]] const EkfState *estimate(unsigned lane) const noexcept;
    [[nodiscard]] bool active() const noexcept { return controls_[committed_].active(); }
    [[nodiscard]] FrameNumber expected_frame() const noexcept
    {
        return controls_[committed_].expected_frame();
    }
    void reset() noexcept;

  private:
    friend class FlightExecutive;
    [[nodiscard]] ComputerReport
    prepare(const MeasurementFrame& frame, unsigned eligible, FlightOutput& candidate,
            SensorFrame& estimates,
            const std::optional<ThrustLimits>& limits = std::nullopt) noexcept;
    void commit(const FlightOutput& candidate) noexcept;
    // The staged lane has advanced once. Check measured evidence against
    // the distinct, still committed bank before permitting a publication.
    [[nodiscard]] bool verified_return(const SensorFrame& estimates,
                                       const FlightOutput& candidate) const noexcept;
    [[nodiscard]] FrameStatus check_epoch(FrameNumber frame, Microseconds release) const noexcept
    {
        return controls_[committed_].check_epoch(frame, release);
    }

    using Bank = std::array<NavigationLane, lane_count>;
    std::array<Bank, 2> banks_{};
    std::array<FlightController, 2> controls_{};
    unsigned committed_{}, isolated_{};
    bool aligned_{};
};

} // namespace opentriplex
