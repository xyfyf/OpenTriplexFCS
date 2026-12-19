// SPDX-License-Identifier: GPL-3.0-or-later
#include "FlightComputer.hpp"

namespace opentriplex
{

bool FlightComputer::align(const Alignments& initial) noexcept
{
    if (active())
        return false;
    const unsigned staging = 1u - committed_;
    for (unsigned i = 0; i < lane_count; ++i) {
        if (!banks_[staging][i].align(initial[i]))
            return false;
    }
    committed_ = staging;
    aligned_ = true;
    return true;
}

bool FlightComputer::prime(Microseconds now, const LaneMeasurements& samples,
                           LaneReports& reports) noexcept
{
    if (!aligned_ || active())
        return false;
    for (unsigned i = 0; i < lane_count; ++i) {
        LaneSample discarded{};
        reports[i] = banks_[committed_][i].update(0, now, samples[i], discarded);
    }
    return true;
}

StartStatus FlightComputer::start(const Aircraft& aircraft, const FlightPlan& route,
                                  const Actuators& previous, FrameNumber first_frame,
                                  Microseconds first_release_us) noexcept
{
    if (!aligned_)
        return StartStatus::Unaligned;
    return controller_.start(aircraft, route, previous, first_frame, first_release_us);
}

ComputerReport FlightComputer::update(const MeasurementFrame& frame, FlightOutput& output) noexcept
{
    ComputerReport report{};
    report.control.status = controller_.check_epoch(frame.number, frame.release_us);
    if (!report.accepted())
        return report;

    // Navigation and control must describe the same frame. Keep the last
    // accepted filters intact until the entire candidate wins a vote.
    SensorFrame estimates{.number = frame.number,
                          .release_us = frame.release_us,
                          .request_return = frame.request_return,
                          .selection = frame.selection};
    const unsigned staging = 1u - committed_;
    for (unsigned i = 0; i < lane_count; ++i) {
        auto& lane = banks_[staging][i];
        lane = banks_[committed_][i];
        report.navigation[i] =
            lane.update(frame.number, frame.release_us, frame.lanes[i], estimates.lanes[i]);
        if (report.navigation[i].health == NavigationHealth::Ready)
            report.ready_mask |= 1u << i;
    }
    report.control = controller_.update(estimates, output);
    if (report.accepted()) {
        committed_ = staging;
        isolated_ = output.isolated_mask;
    }
    return report;
}

bool FlightComputer::realign(unsigned lane, const Alignment& initial) noexcept
{
    if (!active() || lane >= lane_count || !(isolated_ & (1u << lane)))
        return false;
    return banks_[committed_][lane].align(initial);
}

const EkfState *FlightComputer::estimate(unsigned lane) const noexcept
{
    return aligned_ && lane < lane_count ? &banks_[committed_][lane].estimate() : nullptr;
}

void FlightComputer::reset() noexcept
{
    controller_.reset();
    aligned_ = false;
    isolated_ = 0;
    committed_ = 0;
}
} // namespace opentriplex
