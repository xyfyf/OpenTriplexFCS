// SPDX-License-Identifier: GPL-3.0-or-later
// 垂直航段 / Airborne hold, climb, explicit release, descent and go-around.
#include "RotorDirector.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double climb_limit = 1.5, descent_limit = .70, acceleration_limit = .5;

bool height_ok(double h) noexcept
{
    return h >= 2. && h <= 80.;
}
bool pair(unsigned lanes) noexcept
{
    return lanes == 3u || lanes == 5u || lanes == 6u || lanes == 7u;
}
void flag(RotorReport& report, RotorReason reason) noexcept
{
    report.reasons |= static_cast<unsigned>(reason);
}

RotorAction fresh_action(const SensorFrame& frame, RotorReport& report) noexcept
{
    const auto& command = frame.rotor;
    if (command.action > RotorAction::GoAround) {
        flag(report, RotorReason::InvalidCommand);
        return RotorAction::Hold;
    }
    if (command.action != RotorAction::Hold &&
        frame.number - command.issued_frame > RotorDirector::command_lifetime_frames) {
        flag(report, RotorReason::ExpiredCommand);
        return RotorAction::Hold;
    }
    return command.action;
}

bool at_departure(RotorPhase phase) noexcept
{
    return phase == RotorPhase::DepartureHold || phase == RotorPhase::Climbing ||
           phase == RotorPhase::Ready || phase == RotorPhase::DepartureAborted;
}
} // namespace

const char *rotor_phase_name(RotorPhase phase) noexcept
{
    constexpr const char *names[] = {"disabled",      "departure-hold", "climbing",
                                     "ready",         "on-route",       "departure-aborted",
                                     "diverted-hold", "arrival-hold",   "descending",
                                     "final-hover",   "go-around",      "escape-hover"};
    const unsigned index = static_cast<unsigned>(phase);
    return index < std::size(names) ? names[index] : "unknown";
}

bool RotorDirector::start(const RotorProcedure& procedure, const OtPlan& plan,
                          const Aircraft& aircraft) noexcept
{
    if (!plan.count || plan.count > OT_MAX_LEGS ||
        !(aircraft.mass_kg >= 1600. && aircraft.mass_kg <= 3000.))
        return false;
    const auto& first = plan.leg[0];
    const auto& last = plan.leg[plan.count - 1u];
    if (procedure.departure) {
        const auto& start = *procedure.departure;
        if (plan.entry != OT_FROM_HOVER || first.path.kind != OT_LINE ||
            !height_ok(start.initial_height_m) || !height_ok(first.initial_h) ||
            start.initial_height_m > first.initial_h)
            return false;
    }
    if (procedure.arrival) {
        const auto& stop = *procedure.arrival;
        const double final = stop.surface_height_m + stop.final_clearance_m;
        const double initial_clearance = last.final_h - stop.surface_height_m;
        if (plan.loiter_radius != 0. || last.path.kind != OT_LINE || !height_ok(last.final_h) ||
            !height_ok(final) || !height_ok(stop.escape_height_m) ||
            !(stop.final_clearance_m >= 3. && initial_clearance <= 38.) || final > last.final_h ||
            stop.escape_height_m < last.final_h + 2.)
            return false;
    }
    *this = {};
    procedure_ = procedure;
    mass_kg_ = aircraft.mass_kg;
    final_leg_ = plan.count - 1u;
    origin_ = {first.start_n, first.start_e, first.initial_h};
    destination_ = {last.end_n, last.end_e, last.final_h};
    if (procedure.departure) {
        height_ = procedure.departure->initial_height_m;
        phase_ = RotorPhase::DepartureHold;
    } else if (procedure.arrival)
        phase_ = RotorPhase::OnRoute;
    return true;
}

void RotorDirector::move_to(double goal, double speed) noexcept
{
    wing::capture(height_, climb_, goal, 0., speed, acceleration_limit, 2., 80.);
    height_ = std::clamp(height_, 2., 80.);
}

void RotorDirector::arrest() noexcept
{
    // Capture a stationary reference without an altitude or rate step.
    // The reference generator reserves enough height to stop at either edge.
    const double next =
        climb_ - std::clamp(climb_, -acceleration_limit * wing::dt, acceleration_limit * wing::dt);
    height_ = std::clamp(height_ + .5 * (climb_ + next) * wing::dt, 2., 80.);
    climb_ = next;
}

void RotorDirector::departure(const SensorFrame& frame, RotorAction action,
                              RotorReport& report) noexcept
{
    if (frame.request_return || phase_ == RotorPhase::DepartureAborted) {
        phase_ = RotorPhase::DepartureAborted;
        flag(report, RotorReason::EarlyReturn);
        arrest();
        return;
    }
    if (action == RotorAction::Descend || action == RotorAction::GoAround)
        flag(report, RotorReason::WrongPhase);

    const bool stable = pair(report.stable_lanes);
    const bool at_height = height_ == origin_.height && climb_ == 0.;
    if (at_height && stable) {
        if (phase_ != RotorPhase::Ready)
            ready_frame_ = frame.number;
        phase_ = RotorPhase::Ready;
        if (action == RotorAction::Depart) {
            // Require a new command edge after the measured dwell. A
            // departure button held throughout the climb cannot launch.
            const auto since = frame.rotor.issued_frame - ready_frame_;
            const unsigned release =
                since && since < 0x80000000u ? release_pair(frame, action, report) : 0u;
            if (!pair(report.fresh_stable_lanes) && !release)
                flag(report, RotorReason::Readback);
            if (release) {
                phase_ = RotorPhase::OnRoute;
                report.evidence_lanes = release;
            } else if (!report.has(RotorReason::AwaitingPeer))
                flag(report, RotorReason::RenewDeparture);
        }
    } else if (action == RotorAction::Climb && !at_height && pair(report.tracking_lanes) &&
               (phase_ == RotorPhase::Climbing || stable)) {
        report.evidence_lanes = phase_ == RotorPhase::Climbing
                                    ? report.tracking_lanes
                                    : release_pair(frame, action, report);
        if (report.evidence_lanes) {
            phase_ = RotorPhase::Climbing;
            move_to(origin_.height, climb_limit);
        } else {
            flag(report, RotorReason::Readback);
            phase_ = RotorPhase::DepartureHold;
            arrest();
        }
    } else {
        if (action == RotorAction::Depart)
            flag(report, RotorReason::RenewDeparture);
        if (!pair(report.tracking_lanes))
            flag(report, RotorReason::Tracking);
        else if (!stable)
            flag(report, RotorReason::WaitingForStability);
        phase_ = RotorPhase::DepartureHold;
        arrest();
    }
    release_held_ = frame.rotor.action == RotorAction::Depart;
}

void RotorDirector::arrival(const SensorFrame& frame, RotorAction action,
                            RotorReport& report) noexcept
{
    const auto& config = *procedure_.arrival;
    const double goal = config.surface_height_m + config.final_clearance_m;
    const bool tracking = pair(report.tracking_lanes);
    const bool ranging = pair(report.range_lanes);
    const bool stable = pair(report.range_lanes & report.stable_lanes);

    if (action == RotorAction::Climb || action == RotorAction::Depart)
        flag(report, RotorReason::WrongPhase);
    if (action == RotorAction::GoAround || frame.request_return) {
        flag(report, RotorReason::EscapeRequested);
        phase_ = RotorPhase::GoAround;
    }
    // Once lowering has started, loss of a measured range pair or
    // position capture requests a latched climb. No automatic retry.
    if (phase_ != RotorPhase::GoAround && phase_ != RotorPhase::EscapeHover) {
        if (!tracking)
            flag(report, RotorReason::Tracking);
        if (!ranging)
            flag(report, RotorReason::GroundReference);
        if (approach_started_ && (!tracking || !ranging))
            phase_ = RotorPhase::GoAround;
    }
    if (phase_ == RotorPhase::GoAround || phase_ == RotorPhase::EscapeHover) {
        move_to(config.escape_height_m, climb_limit);
        if (height_ == config.escape_height_m && climb_ == 0. && pair(report.stable_lanes))
            phase_ = RotorPhase::EscapeHover;
        return;
    }
    // Both fresh observations must belong to lanes with valid ranging,
    // including both frames when the two feedback buses alternate.
    const unsigned release = action == RotorAction::Descend && phase_ != RotorPhase::Descending
                                 ? release_pair(frame, action, report)
                                 : 0u;
    if (action == RotorAction::Descend && ranging &&
        (phase_ == RotorPhase::Descending || pair(release))) {
        report.evidence_lanes = phase_ == RotorPhase::Descending ? report.range_lanes : release;
        approach_started_ = true;
        phase_ = RotorPhase::Descending;
        move_to(goal, descent_limit);
    } else {
        if (action == RotorAction::Descend && !stable)
            flag(report, RotorReason::WaitingForStability);
        else if (action == RotorAction::Descend && !pair(release))
            flag(report, RotorReason::Readback);
        phase_ = RotorPhase::ArrivalHold;
        arrest();
    }
    if (approach_started_) {
        report.clearance_lanes = report.range_lanes;
        if (!report.evidence_lanes)
            report.evidence_lanes = report.range_lanes;
        if (height_ == goal && climb_ == 0. && stable)
            phase_ = RotorPhase::FinalHover;
    }
}

bool RotorDirector::prepare(const SensorFrame& frame, unsigned eligible,
                            F11RotorReference& reference, RotorReport& report) noexcept
{
    if (!pair(eligible) || (numbered_ && frame.number != last_frame_ + 1u))
        return false;
    numbered_ = true;
    last_frame_ = frame.number;
    if (!pending_.committed || pending_.frame + 1u != frame.number)
        pending_ = {};
    reference = {};
    report = {.phase = phase_};
    if (phase_ == RotorPhase::Disabled || phase_ == RotorPhase::DivertedHold)
        return true;
    const auto action = fresh_action(frame, report);
    if (phase_ == RotorPhase::OnRoute) {
        diverted_ |= frame.request_return;
        if (action != RotorAction::Hold)
            flag(report, RotorReason::WrongPhase);
        return true;
    }

    const bool before_launch = at_departure(phase_);
    report.fresh_stable_lanes = qualify(frame, eligible, !before_launch, report);
    const double previous_climb = climb_;
    if (before_launch)
        departure(frame, action, report);
    else
        arrival(frame, action, report);

    report.phase = phase_;
    report.reference_height_m = height_;
    report.reference_climb_mps = climb_;
    report.reference_acceleration_mps2 =
        std::clamp((climb_ - previous_climb) / wing::dt, -acceleration_limit, acceleration_limit);
    reference.evidence = report.evidence_lanes;
    if (phase_ != RotorPhase::OnRoute) {
        reference.stage = before_launch ? F11_DEPARTURE_HOLD : F11_TERMINAL_HOLD;
        reference.height_m = height_;
        reference.climb_mps = climb_;
        reference.acceleration_mps2 = report.reference_acceleration_mps2;
    }
    return true;
}

void RotorDirector::observe(const F11PilotOutput& accepted) noexcept
{
    if (pending_.fresh && pending_.frame == accepted.frame && pair(accepted.votes)) {
        pending_.eligible &= accepted.votes;
        pending_.fresh &= pending_.eligible;
        pending_.committed = pending_.fresh && pair(pending_.eligible);
    } else
        pending_ = {};
    for (unsigned i = 0; i < lane_count; ++i)
        if (!(accepted.votes & (1u << i)))
            evidence_[i].count = 0;
    if (!procedure_.arrival)
        return;
    const auto& target = accepted.target;
    // A disturbed stop must never be silently promoted to an authorized
    // arrival just because its final hover is close to the destination.
    if (target.diverted || (target.approach.flags & OT_APPROACH_RESTRICTED) ||
        (target.tangent.flags & OT_TANGENT_RESTRICTED)) {
        diverted_ = true;
        if (phase_ == RotorPhase::ArrivalHold || phase_ == RotorPhase::Descending ||
            phase_ == RotorPhase::FinalHover)
            phase_ = approach_started_ ? RotorPhase::GoAround : RotorPhase::DivertedHold;
    }
    if (phase_ != RotorPhase::OnRoute)
        return;
    if (target.phase < OT_BRAKE && accepted.brake)
        diverted_ = true;
    if (target.phase != OT_HOLD)
        return;
    const auto& wing = accepted.action.wing;
    if (wing.mode != OT_ROTOR || wing.blend != 0. ||
        (wing.flags & (OT_RETURN_LATCH | OT_ROTOR_SHORTFALL | OT_NO_AUTHORITY)))
        return;
    const auto& path = target.request.path;
    const double stop = target.progress + target.remaining;
    const double north = path.north + stop * std::cos(path.course);
    const double east = path.east + stop * std::sin(path.course);
    // A premature return creates a different stopping point. It must
    // never be treated as authorization to descend over the intended pad.
    if (diverted_ || target.leg != final_leg_ || path.kind != OT_LINE ||
        !(std::hypot(north - destination_.north, east - destination_.east) <= .05) ||
        !(std::abs(target.altitude - destination_.height) <= .01) || target.climb != 0. ||
        target.speed != 0.) {
        phase_ = RotorPhase::DivertedHold;
        return;
    }
    height_ = target.altitude;
    climb_ = 0.;
    evidence_ = {};
    phase_ = RotorPhase::ArrivalHold;
}
} // namespace opentriplex
