// SPDX-License-Identifier: GPL-3.0-or-later
// 单帧发布事务 / A staged command is private until every release check passes.
#include "FlightExecutive.hpp"
#include "FinalApproach.hpp"
#include "WindDirector.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
bool after_or_equal(Microseconds time, Microseconds reference) noexcept
{
    return time - reference < 0x80000000u;
}

bool in_range(double value, double low, double high) noexcept
{
    return value >= low && value <= high;
}

// The controller screens observations at acquisition release. An observation
// close to expiry must still be young enough at the later publication time.
Microseconds remaining_age(const LaneSample& lane, const NavigationReport& report,
                           Microseconds release) noexcept
{
    auto remaining = [](Microseconds limit, Microseconds age) {
        return age <= limit ? limit - age : 0u;
    };
    return std::min(
        {remaining(FlightController::max_navigation_age_us, release - lane.navigation.time_us),
         remaining(FlightController::max_air_age_us, release - lane.air.time_us),
         remaining(FlightController::max_readback_age_us, release - lane.readback_time_us),
         remaining(NavigationLane::barometer_limit_us, report.age_us[EKF_BARO]),
         remaining(NavigationLane::magnetic_limit_us, report.age_us[EKF_MAG]),
         remaining(NavigationLane::gnss_limit_us, report.age_us[EKF_GNSS])});
}

bool valid_vertical_guidance(const FlightOutput& output) noexcept
{
    const auto& r = output.rotor;
    const unsigned evidence = r.evidence_lanes & output.voting_mask;
    if (r.phase > RotorPhase::EscapeHover ||
        (r.tracking_lanes | r.range_lanes | r.stable_lanes | r.evidence_lanes | r.clearance_lanes) >
            7u ||
        (r.stable_lanes & ~r.tracking_lanes) || (r.range_lanes & ~r.tracking_lanes) ||
        (r.evidence_lanes && (!evidence || !(evidence & (evidence - 1u)))) ||
        (r.clearance_lanes && (!r.evidence_lanes || (r.evidence_lanes & ~r.clearance_lanes) ||
                               (r.clearance_lanes & ~r.range_lanes))))
        return false;
    if (r.phase == RotorPhase::Disabled || r.phase == RotorPhase::DivertedHold ||
        r.phase == RotorPhase::OnRoute)
        return r.clearance_lanes == 0u;
    const bool outbound = r.phase == RotorPhase::DepartureHold || r.phase == RotorPhase::Ready ||
                          r.phase == RotorPhase::Climbing ||
                          r.phase == RotorPhase::DepartureAborted;
    if ((r.phase == RotorPhase::Descending || r.phase == RotorPhase::FinalHover) &&
        !r.clearance_lanes)
        return false;
    if (r.phase == RotorPhase::Climbing && !r.evidence_lanes)
        return false;
    return output.mode == OT_ROTOR && output.route_phase == (outbound ? OT_DEPART : OT_HOLD) &&
           output.target_ground_speed_mps == 0. && output.target_height_m == r.reference_height_m &&
           output.target_climb_mps == r.reference_climb_mps &&
           in_range(r.reference_acceleration_mps2, -.5, .5);
}

} // namespace

bool FlightExecutive::align(const Alignments& initial) noexcept
{
    if (phase_ != ExecutivePhase::Idle && phase_ != ExecutivePhase::Aligned)
        return false;
    if (!computer_.align(initial))
        return false;
    phase_ = ExecutivePhase::Aligned;
    return true;
}

bool FlightExecutive::prime(Microseconds release, const LaneMeasurements& samples,
                            LaneReports& reports) noexcept
{
    return phase_ == ExecutivePhase::Aligned && computer_.prime(release, samples, reports);
}

Activation FlightExecutive::start(const ExecutiveConfig& config, const Aircraft& aircraft,
                                  const FlightPlan& route, const Actuators& previous) noexcept
{
    if (phase_ != ExecutivePhase::Aligned)
        return Activation::NotAligned;
    cruise_ = {};
    if (!config.epoch ||
        (last_epoch_ && (config.epoch == last_epoch_ || config.epoch - last_epoch_ >= 0x80000000u)))
        return Activation::InvalidEpoch;

    // Only consume an epoch after all components have been initialized.
    if (config.cruise) {
        cruise_ = review_cruise(aircraft, route, *config.cruise);
        if (!cruise_.accepted())
            return Activation::CruiseRestricted;
    }
    PowerBudget power{};
    if (!power.start(config.power, previous, config.first_release_us))
        return Activation::InvalidPower;
    tentative_monitor_.reset();
    if (!tentative_monitor_.start(config.tracking, previous, config.first_release_us))
        return Activation::InvalidMonitor;
    if (computer_.start(aircraft, route, previous, config.first_frame, config.first_release_us) !=
        StartStatus::Ready)
        return Activation::ControllerRejected;

    power_ = power;
    committed_monitor_ = tentative_monitor_;
    previous_ = previous;
    last_epoch_ = config.epoch;
    nominal_us_ = config.first_release_us;
    last_clock_us_ = nominal_us_ - period_us;
    phase_ = ExecutivePhase::Collecting;
    return Activation::Ready;
}

bool FlightExecutive::realign(unsigned lane, const Alignment& initial) noexcept
{
    return phase_ == ExecutivePhase::Collecting && computer_.realign(lane, initial);
}

const EkfState *FlightExecutive::estimate(unsigned lane) const noexcept
{
    return computer_.estimate(lane);
}

ReleaseStatus FlightExecutive::inhibit(ReleaseStatus cause) noexcept
{
    if (phase_ != ExecutivePhase::Inhibited) {
        fault_ = cause;
        phase_ = ExecutivePhase::Inhibited;
        pending_ = {};
        candidate_ = {};
    }
    return fault_;
}

bool FlightExecutive::valid_proposal() const noexcept
{
    const auto& out = candidate_;
    const unsigned mask = out.voting_mask;
    if (out.frame != computer_.expected_frame() || estimates_.number != out.frame ||
        (mask != 3u && mask != 5u && mask != 6u && mask != 7u) || out.selected_lane >= lane_count ||
        !(mask & (1u << out.selected_lane)) || out.isolated_mask > 7u || (mask & out.isolated_mask))
        return false;
    for (unsigned lane = 0; lane < lane_count; ++lane) {
        if (!(mask & (1u << lane)))
            continue;
        const auto& sample = estimates_.lanes[lane];
        if (!sample.qualified || sample.frame != out.frame)
            return false;
    }
    if (!valid_vertical_guidance(out))
        return false;
    if (!valid_approach_report(out.approach) ||
        (out.diverted &&
         (out.approach.flags || out.route_phase < OT_BRAKE || out.rotor.clearance_lanes)))
        return false;
    if (out.approach.flags & OT_APPROACH_ACTIVE) {
        if (out.route_phase < OT_BRAKE ||
            out.target_ground_speed_mps != out.approach.reference_speed_mps || out.selected_axes ||
            (out.route_phase == OT_HOLD && out.target_ground_speed_mps != 0.) ||
            ((out.approach.flags & OT_APPROACH_RESTRICTED) && out.rotor.clearance_lanes))
            return false;
    }
    if (out.mode >= OT_FALLBACK || out.route_phase > OT_HOLD || out.leg >= OT_MAX_LEGS ||
        (out.selected_axes | out.rejoining_axes) > 7u || (out.selected_axes & out.rejoining_axes) ||
        out.slew_mask >= (1u << F11_EFFECTORS) || !std::isfinite(out.residual_thrust_n) ||
        !std::isfinite(out.residual_torque_nm.forward) ||
        !std::isfinite(out.residual_torque_nm.right) ||
        !std::isfinite(out.residual_torque_nm.down) || (out.protection_flags & OT_NO_AUTHORITY) ||
        !in_range(out.energy_weight, 0., 1.) || !in_range(out.bank_weight, 0., out.energy_weight) ||
        !in_range(out.heading_weight, 0., out.energy_weight) ||
        !in_range(out.target_height_m, 2., 80.) ||
        !in_range(out.target_ground_speed_mps, 0., 80.) ||
        !in_range(out.target_climb_mps, -2., 2.) ||
        !in_range(out.target_course_rad, -2. * F11_HALF_PI, 2. * F11_HALF_PI) ||
        !in_range(out.target_true_airspeed_mps, 0., 77.) || !in_range(out.roll_rad, -.24, .24) ||
        !in_range(out.pitch_rad, -.24, .24) ||
        !in_range(out.yaw_rad, -2. * F11_HALF_PI, 2. * F11_HALF_PI))
        return false;
    const auto& performance = out.wing;
    const auto& air = estimates_.lanes[out.selected_lane].air;
    if (!wing::valid_wind_report(out.wind, air.wind_mps.north, air.wind_mps.east, air.wind_mps.down,
                                 out.target_climb_mps, out.target_ground_speed_mps,
                                 out.protection_flags) ||
        (out.wind.status != OT_WIND_OFF &&
         ((out.route_phase != OT_ENROUTE && out.route_phase != OT_LOITER) ||
          out.wind.bearing_rad != out.target_course_rad || out.selected_axes ||
          out.rejoining_axes)))
        return false;
    const double step = (out.mode == OT_RELOAD ? .30 : .34) * F11_DT;
    const double ceiling = std::max(performance.tilt_ceiling_rad, previous_.tilt_radians[0] - step);
    if (!performance.within_limits() || performance.forecast_axial_mps > air.axial_speed_mps ||
        bool(performance.flow.history.active) != (air.axial_speed_mps >= 25.) ||
        bool(performance.flow.history.held) != bool(out.protection_flags & OT_FLOW_LIMIT) ||
        (performance.flow.limiting && performance.roll_feedforward_rad_s != 0.) ||
        performance.lateral_limit_mps2 > 1.4 * performance.flow.bank_fraction ||
        std::abs(performance.roll_feedforward_rad_s) > .12 * out.bank_weight ||
        performance.combined_support_fraction !=
            air.wing_support_fraction + performance.measured_rotor_fraction ||
        (!performance.level_support_possible && !(out.protection_flags & OT_ROTOR_SHORTFALL)) ||
        out.target_true_airspeed_mps < performance.min_true_airspeed_mps ||
        (out.bank_weight > 0. &&
         std::abs(performance.lateral_mps2) > performance.lateral_limit_mps2) ||
        out.command.tilt_radians[0] > ceiling + 1.e-12)
        return false;
    return out.command.follows(previous_, out.mode);
}

Preparation FlightExecutive::prepare(const MeasurementFrame& frame) noexcept
{
    Preparation report{};
    if (phase_ == ExecutivePhase::Pending)
        return {.status = ReleaseStatus::Pending};
    if (phase_ == ExecutivePhase::Inhibited)
        return {.status = ReleaseStatus::Inhibited};
    if (phase_ != ExecutivePhase::Collecting)
        return report;
    const auto epoch = computer_.check_epoch(frame.number, frame.release_us);
    if (epoch == FrameStatus::OutOfSequence)
        return {.status = ReleaseStatus::WrongFrame};
    if (epoch != FrameStatus::Accepted)
        return {.status = ReleaseStatus::OutsideSampleWindow};

    // 1. Screen complete feedback vectors before looking at the commands.
    tentative_monitor_ = committed_monitor_;
    report.tracking = tentative_monitor_.inspect(frame);
    if (!report.tracking.accepted()) {
        report.status = inhibit(report.tracking.failed_axes ? ReleaseStatus::TrackingFailure
                                                            : ReleaseStatus::NoTrackingAgreement);
        return report;
    }
    // 2. Advance navigation and the controller in the inactive bank.
    report.computer =
        computer_.prepare(frame, report.tracking.usable_lanes, candidate_, estimates_);
    if (!report.computer.accepted()) {
        report.status = inhibit(ReleaseStatus::ControlRefused);
        return report;
    }
    if (!valid_proposal()) {
        report.status = inhibit(ReleaseStatus::InvalidProposal);
        return report;
    }
    for (unsigned i = 0; i < lane_count; ++i) {
        remaining_age_us_[i] = remaining_age(estimates_.lanes[i], report.computer.navigation[i],
                                             estimates_.release_us);
        if (!(candidate_.rotor.clearance_lanes & (1u << i)))
            continue;
        const auto& range = estimates_.lanes[i].navigation.clearance;
        if (!range || frame.release_us - range->time_us > RotorDirector::max_range_age_us) {
            report.status = inhibit(ReleaseStatus::InvalidProposal);
            return report;
        }
        remaining_age_us_[i] =
            std::min(remaining_age_us_[i],
                     RotorDirector::max_range_age_us - (frame.release_us - range->time_us));
    }
    // 3. Return an identifier and diagnostics, never the candidate vector.
    phase_ = ExecutivePhase::Pending;
    pending_ = {last_epoch_, frame.number};
    report.ticket = pending_;
    report.status = ReleaseStatus::Prepared;
    return report;
}

ReleaseStatus FlightExecutive::check_deadline(Microseconds now) noexcept
{
    if (phase_ == ExecutivePhase::Inhibited)
        return ReleaseStatus::Inhibited;
    if (phase_ != ExecutivePhase::Collecting && phase_ != ExecutivePhase::Pending)
        return ReleaseStatus::Inactive;
    if (!after_or_equal(now, last_clock_us_))
        return inhibit(ReleaseStatus::ClockReversed);
    last_clock_us_ = now;
    if (after_or_equal(now, nominal_us_ + closes_us))
        return inhibit(ReleaseStatus::Deadline);
    return phase_ == ExecutivePhase::Pending ? ReleaseStatus::Pending : ReleaseStatus::Collecting;
}

ReleaseReport FlightExecutive::publish(const ReleasePermit& permit, Microseconds now,
                                       Publication& output) noexcept
{
    // Use the original schedule, so measurement jitter cannot move a deadline.
    const auto status = check_deadline(now);
    if (status != ReleaseStatus::Pending)
        return {.status = status};
    if (permit.ticket != pending_)
        return {.status = ReleaseStatus::WrongTicket};
    if (!after_or_equal(now, nominal_us_ + opens_us))
        return {.status = ReleaseStatus::TooEarly};
    if (now - permit.issued_us > maximum_permit_age_us ||
        !after_or_equal(permit.issued_us, nominal_us_ + opens_us))
        return {.status = ReleaseStatus::PermitTime};
    if (!permit.authorized || permit.permitted_lanes > 7u ||
        (permit.permitted_lanes & candidate_.voting_mask) != candidate_.voting_mask)
        return {.status = inhibit(ReleaseStatus::PermissionDenied)};
    if (pending_.epoch != last_epoch_ || pending_.frame != candidate_.frame || !valid_proposal())
        return {.status = inhibit(ReleaseStatus::InvalidProposal)};

    // Never remove a voter here. The accepted lane and entire vector
    // were computed from the original vote, which may no longer be valid.
    unsigned expired = 0;
    for (unsigned i = 0; i < lane_count; ++i)
        if ((candidate_.voting_mask & (1u << i)) &&
            now - estimates_.release_us > remaining_age_us_[i])
            expired |= 1u << i;
    if (expired)
        return {.status = inhibit(ReleaseStatus::StaleData), .expired_lanes = expired};

    // 4. Stage electrical accounting and the measured command history.
    PowerBudget power = power_;
    ReleaseReport result{};
    result.power = power.admit(estimates_, candidate_, permit.supply, now,
                               nominal_us_ + period_us + closes_us);
    if (!result.power.allowed()) {
        result.status = inhibit(ReleaseStatus::PowerRefused);
        return result;
    }
    if (!tentative_monitor_.record(candidate_.command, now)) {
        result.status = inhibit(ReleaseStatus::MonitorRefused);
        return result;
    }

    // 5. No fallible operation remains. Advance all histories together.
    // This is a software transaction, not an acknowledgement from hardware.
    const Publication accepted{pending_, now, candidate_};
    computer_.commit(candidate_);
    committed_monitor_ = tentative_monitor_;
    power_ = power;
    previous_ = candidate_.command;
    nominal_us_ += period_us;
    phase_ = ExecutivePhase::Collecting;
    pending_ = {};
    output = accepted;
    result.status = ReleaseStatus::Published;
    return result;
}

void FlightExecutive::stop() noexcept
{
    phase_ = ExecutivePhase::Idle;
    computer_.reset();
    committed_monitor_.reset();
    tentative_monitor_.reset();
    candidate_ = {};
    estimates_ = {};
    pending_ = {};
    power_ = {};
    cruise_ = {};
    previous_ = {};
    nominal_us_ = last_clock_us_ = 0;
    remaining_age_us_ = {};
    fault_ = ReleaseStatus::Inactive;
}
} // namespace opentriplex
