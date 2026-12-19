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
    [[nodiscard]] bool active() const noexcept { return controller_.active(); }
    [[nodiscard]] FrameNumber expected_frame() const noexcept
    {
        return controller_.expected_frame();
    }
    void reset() noexcept;

  private:
    using Bank = std::array<NavigationLane, lane_count>;
    std::array<Bank, 2> banks_{};
    FlightController controller_{};
    unsigned committed_{}, isolated_{};
    bool aligned_{};
};

} // namespace opentriplex
