// SPDX-License-Identifier: GPL-3.0-or-later
#include "FlightComputer.hpp"
#include "LocalProjection.hpp"
#include "Reload.hpp"
#include "GuidanceReview.hpp"
#include <algorithm>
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
    if (report.accepted() && !verified_return(estimates, candidate))
        report.control.status = FrameStatus::ControlRejected;
    return report;
}

bool FlightComputer::verified_return(const SensorFrame& frame,
                                     const FlightOutput& out) const noexcept
{
    const auto lane = out.selected_lane;
    if (lane >= lane_count || !(out.voting_mask & (1u << lane)))
        return false;
    const auto& old = controls_[committed_];
    const auto& control = old.pilot_.lane[lane].control;
    const auto& staged = controls_[1u - committed_].pilot_.lane[lane];
    const auto& r = out.wing.reload;
    const bool returning = out.mode == OT_RELOAD || out.mode == OT_DECELERATE;
    const bool release = r.flags & OT_RELOAD_RELEASE;
    if (!valid_reload_report(r) || staged.control.wing.mode != out.mode ||
        staged.control.wing.protection != out.wing.measured_protection ||
        bool(out.protection_flags & OT_WAIT_FOR_ROTORS) != returning ||
        bool(out.protection_flags & OT_RETURN_LATCH) != returning ||
        bool(out.protection_flags & OT_RELOAD_LIMITED) != (returning && reload_blocks_braking(r)) ||
        bool(r.flags) != (returning || release))
        return false;

    const auto& sample = frame.lanes[lane];
    if (!old.confirms_envelope(frame, out) ||
        !old.confirms_selection(frame, out) || !old.confirms_turn(frame, out) ||
        !old.confirms_vector(frame, out) ||
        !old.confirms_moments(frame, out) || !old.confirms_wind(frame, out) ||
        !old.confirms_slip(frame, out) || !old.confirms_attitude(frame, out) ||
        !old.confirms_rate(frame, out) || !old.confirms_climb(frame, out) ||
        !controls_[1u - committed_].confirms_feedback(frame, out) ||
        !review_yaw(old.pilot_.yaw, staged.control.yaw, out) ||
        !review_stop(old.pilot_.plan, staged.route, sample, out))
        return false;
    // The previous accepted input bank is independent of the director's
    // sample counters. Verify both halves of a staggered release against it.
    const auto& rotor = out.rotor;
    if (rotor.carried_lanes) {
        const unsigned pair = rotor.evidence_lanes & out.voting_mask;
        if (!(pair & rotor.carried_lanes) || !(pair & rotor.fresh_stable_lanes) ||
            (pair & ~rotor.stable_lanes) || (old.pilot_.quarantine & pair))
            return false;
        for (unsigned i = 0; i < lane_count; ++i) {
            const unsigned bit = 1u << i;
            if (!(pair & bit))
                continue;
            const auto& last = old.history_[i];
            const auto elapsed = frame.lanes[i].readback_time_us - last.readback_us;
            if (!last.valid || elapsed >= 0x80000000u ||
                bool(rotor.carried_lanes & bit) != (elapsed == 0u) ||
                bool(rotor.fresh_stable_lanes & bit) != (elapsed != 0u))
                return false;
        }
    }
    if (!r.flags)
        return true;

    const auto& history = old.history_[lane];
    const bool repeated = history.valid && sample.readback_time_us == history.readback_us;
    if (!old.confirms_reload(frame, out, repeated) || !(r.flags & OT_RELOAD_OBSERVED) ||
        r.rotor_fraction != out.wing.measured_rotor_fraction ||
        r.combined_fraction != out.wing.combined_support_fraction ||
        bool(r.flags & OT_RELOAD_PEER) != bool(staged.control.wing.release_deferred) ||
        ((r.flags & (OT_RELOAD_PAIRED | OT_RELOAD_PEER)) && !(out.realigned_mask & (1u << lane))))
        return false;

    const auto& moments = out.feedback.lane[lane].moments;
    const bool limited = out.moment_hold || moments.negative_mask || moments.positive_mask ||
                         moments.box.short_corners || (out.protection_flags & OT_VECTOR_LIMIT) ||
                         (out.thrust_vector.flags &&
                          out.wing.combined_support_fraction < out.thrust_vector.floor_fraction) ||
                         std::abs(out.residual_thrust_n) > 150. ||
                         std::abs(out.residual_torque_nm.forward) > 150. ||
                         std::abs(out.residual_torque_nm.right) > 150. ||
                         std::abs(out.residual_torque_nm.down) > 50.;
    if (!limited && (r.flags & OT_RELOAD_COMMAND_LIMIT))
        return false;
    const bool qualifying = !limited && (r.flags & OT_RELOAD_HOVER_SAMPLE) &&
                            out.route_phase == OT_HOLD && (out.mode == OT_DECELERATE || release) &&
                            out.energy_weight == 0.;
    const auto& last = control.wing;
    const unsigned before =
        last.started && last.frame + 1u == out.frame && last.returning ? last.vertical : 0u;
    const unsigned samples = qualifying ? std::min(rotor_takeover_samples, before + !repeated) : 0u;
    if (r.samples != samples || staged.control.wing.vertical != (release ? 0u : samples))
        return false;
    if (r.flags & OT_RELOAD_PAIRED) {
        if (!last.release_deferred || last.frame + 1u != out.frame || !repeated)
            return false;
        // The complementary fresh observation must belong to the
        // actual winning pair, with its own uninterrupted dwell.
        for (unsigned i = 0; i < lane_count; ++i) {
            const auto& peer = old.pilot_.lane[i].control.wing;
            const auto& prior = old.history_[i];
            if (i != lane && (out.voting_mask & (1u << i)) && prior.valid &&
                frame.lanes[i].readback_time_us != prior.readback_us && peer.returning &&
                peer.frame + 1u == out.frame && peer.vertical + 1u >= rotor_takeover_samples &&
                controls_[1u - committed_].pilot_.lane[i].control.wing.mode == OT_ROTOR)
                return true;
        }
        return false;
    }
    return !release || (out.mode == OT_ROTOR && samples == rotor_takeover_samples && !repeated);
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
