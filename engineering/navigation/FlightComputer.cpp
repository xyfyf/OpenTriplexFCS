// SPDX-License-Identifier: GPL-3.0-or-later
#include "FlightComputer.hpp"
#include "LocalProjection.hpp"
#include <cmath>

namespace opentriplex
{
namespace
{
bool fits_chart(const OtPlan& plan) noexcept
{
    // The route compiler accepts a larger northing than this estimator.
    // Inspect the actual tangent geometry, including the extrema of arcs
    // traversed between fixes and the full circumference of a final orbit.
    for (unsigned i = 0; i < plan.count; ++i) {
        const auto& leg = plan.leg[i];
        if (!LocalProjection::contains({leg.start_n, leg.start_e, -leg.initial_h}) ||
            !LocalProjection::contains({leg.end_n, leg.end_e, -leg.final_h}))
            return false;
        if (leg.path.kind != OT_ORBIT)
            continue;
        const double radius = leg.path.radius;
        const double sweep = leg.length / std::abs(radius);
        const bool full_circle = i + 1 == plan.count && plan.loiter_radius != 0.;
        for (unsigned k = 0; k < 4; ++k) {
            const double course = double(k) * F11_HALF_PI;
            const double angle = (course - leg.start_course) * std::copysign(1., radius);
            const double turn = std::atan2(std::sin(angle), std::cos(angle));
            if (!full_circle && (turn < 0. || turn > sweep))
                continue;
            const double north = leg.path.north + radius * std::sin(course);
            const double east = leg.path.east - radius * std::cos(course);
            if (!LocalProjection::contains({north, east, -leg.initial_h}))
                return false;
        }
    }
    return true;
}

bool stop_fits_chart(const F11Pilot& pilot, unsigned voters) noexcept
{
    // A selected heading, speed or early return can change the stopping
    // point. Check the revised line on entry to braking, for every voter.
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& state = pilot.lane[i].route;
        if (!(voters & (1u << i)) || state.phase < OT_BRAKE || state.clock)
            continue;
        if (state.approach.active) {
            // The distance-controlled stop retains the planned endpoint.
            // Only a tangent return has a new anchor and stopping line.
            if (state.leg + 1u != pilot.plan.count || state.diverted)
                return false;
            const auto& leg = pilot.plan.leg[state.leg];
            if (!LocalProjection::contains({leg.end_n, leg.end_e, -state.height}))
                return false;
            continue;
        }
        OtBrake brake{};
        if (!ot_brake(state.entry_speed, state.entry_accel, 0., &brake))
            return false;
        const double n = state.anchor_n + brake.stop_distance * std::cos(state.heading);
        const double e = state.anchor_e + brake.stop_distance * std::sin(state.heading);
        if (!LocalProjection::contains({n, e, -state.height}))
            return false;
    }
    return true;
}
} // namespace

bool FlightComputer::align(const Alignments& initial) noexcept
{
    if (active())
        return false;
    const unsigned staging = 1u - committed_;
    for (unsigned i = 0; i < lane_count; ++i) {
        if (!LocalProjection::same_frame(initial[0].reference, initial[i].reference) ||
            !banks_[staging][i].align(initial[i]))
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
    auto& control = controls_[committed_];
    const auto status = control.start(aircraft, route, previous, first_frame, first_release_us);
    if (status == StartStatus::Ready && !fits_chart(control.pilot_.plan)) {
        control.reset();
        return StartStatus::InvalidRoute;
    }
    return status;
}

ComputerReport FlightComputer::update(const MeasurementFrame& frame, FlightOutput& output) noexcept
{
    SensorFrame estimates{};
    FlightOutput candidate{};
    const auto report = prepare(frame, 7u, candidate, estimates);
    if (report.accepted()) {
        commit(candidate);
        output = candidate;
    }
    return report;
}

ComputerReport FlightComputer::prepare(const MeasurementFrame& frame, unsigned eligible,
                                       FlightOutput& candidate, SensorFrame& estimates,
                                       const std::optional<ThrustLimits>& limits) noexcept
{
    ComputerReport report{};
    report.control.status = check_epoch(frame.number, frame.release_us);
    if (!report.accepted())
        return report;

    // Navigation and control must describe the same frame. Keep the last
    // accepted filters intact until the entire candidate wins a vote.
    estimates = {.number = frame.number,
                 .release_us = frame.release_us,
                 .request_return = frame.request_return,
                 .selection = frame.selection,
                 .rotor = frame.rotor,
                 .thrust_limits = limits};
    const unsigned staging = 1u - committed_;
    for (unsigned i = 0; i < lane_count; ++i) {
        auto& lane = banks_[staging][i];
        lane = banks_[committed_][i];
        report.navigation[i] =
            lane.update(frame.number, frame.release_us, frame.lanes[i], estimates.lanes[i]);
        // Keep estimating in a shadow lane so a feedback disagreement
        // alone cannot create an irreversible gap in the IMU stream.
        if (!(eligible & (1u << i)))
            estimates.lanes[i].qualified = false;
        if (estimates.lanes[i].qualified)
            report.ready_mask |= 1u << i;
    }
    controls_[staging] = controls_[committed_];
    report.control = controls_[staging].update(estimates, candidate);
    if (report.accepted() && !stop_fits_chart(controls_[staging].pilot_, candidate.voting_mask))
        report.control.status = FrameStatus::RouteRejected;
    return report;
}

void FlightComputer::commit(const FlightOutput& candidate) noexcept
{
    committed_ = 1u - committed_;
    isolated_ = candidate.isolated_mask;
}

bool FlightComputer::realign(unsigned lane, const Alignment& initial) noexcept
{
    if (!active() || lane >= lane_count || !(isolated_ & (1u << lane)))
        return false;
    auto& navigation = banks_[committed_][lane];
    return LocalProjection::same_frame(navigation.estimate().ref, initial.reference) &&
           navigation.align(initial);
}

const EkfState *FlightComputer::estimate(unsigned lane) const noexcept
{
    return aligned_ && lane < lane_count ? &banks_[committed_][lane].estimate() : nullptr;
}

void FlightComputer::reset() noexcept
{
    for (auto& control : controls_)
        control.reset();
    aligned_ = false;
    isolated_ = 0;
    committed_ = 0;
}
} // namespace opentriplex
