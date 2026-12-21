// SPDX-License-Identifier: GPL-3.0-or-later
#include "FlightController.hpp"
#include "FlightChecks.hpp"
#include "wing_internal.h"
#include "EnergyProtection.hpp"
#include "CorridorProtection.hpp"
#include "PathRetiming.hpp"
#include "Reload.hpp"
#include "TurnDirector.hpp"
#include "SpeedChange.hpp"
#include "WindDirector.hpp"
#include "WindReview.hpp"
#include "WindVote.hpp"
#include "AttitudeReview.hpp"
#include "RateReview.hpp"
#include "WindResponse.hpp"
#include "VectorSupport.hpp"
#include "VectorDirector.hpp"
#include "BalanceDirector.hpp"
#include "CommandFeedback.hpp"
#include "MomentGuard.hpp"
#include "SlipControl.hpp"
#include "ClimbPower.hpp"
#include "ClimbReview.hpp"
#include "vote11.h"
#include "ThrustBounds.hpp"
#include "RotorSupport.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{

bool in_range(double x, double low, double high) noexcept
{
    return x >= low && x <= high;
}

bool permitted(const EnvelopeReport& r, const FlightOutput& out) noexcept
{
    if (!r.allowed() || (out.voting_mask & ~r.lanes) || !in_range(out.energy_weight, 0., 1.) ||
        !in_range(out.bank_weight, 0., out.energy_weight) ||
        r.thrust_available_n != out.thrust_bound_n || !out.command.valid_command() ||
        !in_range(out.wing.tilt_ceiling_rad, 0., r.max_tilt_rad))
        return false;
    for (double angle : out.command.tilt_radians)
        if (!in_range(angle, r.min_tilt_rad, r.max_tilt_rad))
            return false;
    if (out.energy_weight > 0.) {
        const double up = F11_G + std::max(0., out.wing.vertical_accel_mps2);
        if (!std::isfinite(out.wing.vertical_accel_mps2) ||
            !(std::hypot(up, out.wing.lateral_limit_mps2) <= F11_G * r.positive_load_g + 1.e-9) ||
            (out.bank_weight > 0. &&
             !(std::abs(out.wing.lateral_mps2) <= out.wing.lateral_limit_mps2)))
            return false;
    }
    return true;
}

bool valid_aircraft(const Aircraft& aircraft) noexcept
{
    const auto& cg = aircraft.center_of_gravity_m;
    return in_range(aircraft.mass_kg, 1600, 3000) && in_range(cg.forward, -.35, .35) &&
           in_range(cg.right, -.35, .35) && in_range(cg.down, -.35, .35);
}

F11Actuators pack(const Actuators& source) noexcept
{
    F11Actuators result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        result.thrust[i] = source.thrust_newtons[i];
        result.tilt[i] = source.tilt_radians[i];
    }
    for (unsigned i = 0; i < F11_SURFACES; ++i)
        result.surface[i] = source.surface_radians[i];
    return result;
}

Actuators unpack(const F11Actuators& source) noexcept
{
    Actuators result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        result.thrust_newtons[i] = source.thrust[i];
        result.tilt_radians[i] = source.tilt[i];
    }
    for (unsigned i = 0; i < F11_SURFACES; ++i)
        result.surface_radians[i] = source.surface[i];
    return result;
}

F11Sense estimate(const LaneSample& lane, const Aircraft& aircraft,
                  Microseconds release_us) noexcept
{
    const auto& nav = lane.navigation;
    const auto& q = nav.attitude;
    const auto& rate = nav.angular_rate_rad_s;
    const auto& wind = lane.air.wind_mps;
    const auto& cg = aircraft.center_of_gravity_m;
    return {
        .nav =
            {
                .p = {nav.position_m.north, nav.position_m.east, nav.position_m.down},
                .v = {nav.velocity_mps.north, nav.velocity_mps.east, nav.velocity_mps.down},
                .q = {q.w, q.x, q.y, q.z},
                .omega = {rate.forward, rate.right, rate.down},
            },
        .feedback = pack(lane.measured),
        .speed = lane.air.axial_speed_mps,
        .wind = {wind.north, wind.east, wind.down},
        .density = lane.air.density_kg_m3,
        .mass = aircraft.mass_kg,
        .cg = {cg.forward, cg.right, cg.down},
        .wing_fraction = lane.air.wing_support_fraction,
        .winding = .5,
        .wind_stamp = lane.air.wind_time_us ? OtWindStamp{1u, *lane.air.wind_time_us, release_us}
                                            : OtWindStamp{},
    };
}

FrameStatus translate(unsigned reason) noexcept
{
    switch (reason) {
    case F11_PILOT_OK:
        return FrameStatus::Accepted;
    case F11_PILOT_SEQUENCE:
        return FrameStatus::OutOfSequence;
    case F11_PILOT_SENSORS:
        return FrameStatus::InsufficientSensors;
    case F11_PILOT_PATH:
        return FrameStatus::RouteRejected;
    case F11_PILOT_CONTROL:
        return FrameStatus::ControlRejected;
    case F11_PILOT_CONSENSUS:
        return FrameStatus::NoConsensus;
    case F11_PILOT_LIMIT:
        return FrameStatus::AuthorityExhausted;
    default:
        return FrameStatus::InvalidInput;
    }
}

FlightOutput publication(const F11PilotOutput& result) noexcept
{
    const auto& action = result.action;
    const auto& transfer = action.wing;
    return {
        .frame = result.frame,
        .command = unpack(action.command),
        .selected_lane = result.selected,
        .voting_mask = result.votes,
        .isolated_mask = result.quarantine,
        .carried_readback_mask = result.carried_readback,
        .crossing_rule = result.gate_rule,
        .realigned_mask = result.realigned,
        .resynchronized_mask = result.resynchronized,
        .leg = result.target.leg,
        .route_phase = result.target.phase,
        .mode = transfer.mode,
        .protection_flags = transfer.flags,
        .slew_mask = action.slew_mask,
        .returning = result.brake != 0,
        .diverted = result.target.diverted != 0,
        .target_height_m = result.target.altitude,
        .target_ground_speed_mps = result.target.speed,
        .target_climb_mps = result.target.climb,
        .target_course_rad = result.guidance.course_rad,
        .target_true_airspeed_mps = transfer.tas_sp,
        .selected_axes = result.guidance.selected,
        .rejoining_axes = result.guidance.rejoining,
        .selection_flags = result.guidance.flags,
        .roll_rad = action.roll_ref,
        .pitch_rad = action.pitch_ref,
        .yaw_rad = action.yaw_ref,
        .energy_weight = transfer.blend,
        .bank_weight = transfer.lateral_blend,
        .heading_weight = transfer.heading_blend,
        .surface_priority = action.surface_priority,
        .residual_thrust_n = action.residual[0],
        .residual_torque_nm = {action.residual[1], action.residual[2], action.residual[3]},
        .wing =
            {
                .lift_ratio = transfer.reserve,
                .forecast_lift_ratio = transfer.load.forecast_reserve,
                .forecast_axial_mps = transfer.load.forecast_axial_mps,
                .available_lift_mps2 = transfer.load.available_mps2,
                .climb_limit_mps2 = transfer.load.climb_limit_mps2,
                .lateral_limit_mps2 = transfer.lateral_limit,
                .min_true_airspeed_mps = transfer.load.tas_floor_mps,
                .airspeed_feedforward_mps2 = transfer.load.tas_rate_feed_mps2,
                .path_error_m = transfer.track.error,
                .path_course_rad = transfer.track.course,
                .lateral_mps2 = transfer.track.lateral,
                .yaw_rate_rad_s = action.yaw_rate_rad_s,
                .path_curvature_per_m = transfer.track.curvature,
                .turn_curvature_per_m = transfer.track.turn_curvature,
                .turn_gradient_per_m2 = transfer.track.turn_gradient,
                .preview_half_width_m = result.target.request.turn.half_width_m,
                .roll_feedforward_rad_s = transfer.roll_rate_ff,
                .energy_error_j_kg = transfer.energy,
                .energy_rate_request_w_kg = transfer.power_sp,
                .measured_rotor_fraction = transfer.rotor.measured_fraction,
                .combined_support_fraction = transfer.rotor.combined_fraction,
                .tilt_ceiling_rad = transfer.tilt_ceiling,
                .level_support_possible = transfer.rotor.can_support != 0,
                .flow = transfer.flow,
                .energy_guard = transfer.energy_guard,
                .corridor = transfer.corridor,
                .reload = transfer.reload,
                .slip = transfer.slip,
                .climb_power = transfer.climb_power,
                .climb_feed_mps2 = transfer.climb_feed_mps2,
                .measured_protection = transfer.measured_protection,
                .wind_response = transfer.wind_response,
                .thrust_accel_mps2 = transfer.thrust_accel,
                .vertical_accel_mps2 = transfer.vertical_accel,
                .pitch_upper_rad = transfer.pitch_upper,
            },
        .approach = result.target.approach,
        .tangent = result.target.tangent,
        .wind = result.guidance.wind,
        .turn = result.guidance.turn,
        .thrust_vector = action.thrust_vector,
        .balance = action.balance,
        .feedback = result.feedback,
        .moment_hold = action.moment_hold != 0u,
        .thrust_bound_n = transfer.rotor.thrust_bound_n,
        .launch = result.target.launch,
        .target_acceleration_mps2 = result.target.acceleration,
        .target_climb_accel_mps2 = result.target.climb_accel,
        .vertical_path = wing::published_profile(result.target, result.guidance.selected |
                                                                    result.guidance.rejoining),
        .attitude_profile = action.attitude_profile,
        .rates = action.rates,
    };
}
} // namespace

bool Actuators::within_limits() const noexcept
{
    const auto raw = pack(*this);
    return f11_bounds(&raw);
}

bool Actuators::valid_command() const noexcept
{
    if (!within_limits())
        return false;
    for (double angle : tilt_radians)
        if (angle != tilt_radians[0])
            return false;
    return true;
}

bool Actuators::follows(const Actuators& previous, unsigned mode) const noexcept
{
    if (mode >= OT_FALLBACK || !valid_command() || !previous.valid_command())
        return false;
    const bool returning = mode == OT_RELOAD || mode == OT_DECELERATE;
    const double max_tilt_step = (returning ? maximum_return_tilt_rate : .34) * F11_DT;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double change = tilt_radians[i] - previous.tilt_radians[i];
        if ((returning && change > 0.) || std::abs(change) > max_tilt_step + 1.e-12 ||
            std::abs(thrust_newtons[i] - previous.thrust_newtons[i]) > F11_THRUST_STEP_N + 1.e-9)
            return false;
    }
    for (unsigned i = 0; i < F11_SURFACES; ++i)
        if (std::abs(surface_radians[i] - previous.surface_radians[i]) >
            F11_SURFACE_STEP_RAD + 1.e-12)
            return false;
    return true;
}

bool WingDiagnostics::within_limits() const noexcept
{
    return valid_reload_report(reload) && wing::valid_slip_report(slip) &&
           wing::valid_wind_response(wind_response, slip.base_rad_s) &&
           in_range(thrust_accel_mps2, -2.1, 2.5) && in_range(vertical_accel_mps2, -2., 2.) &&
           in_range(pitch_upper_rad, -.10, .21) && valid_climb_power(climb_power) &&
           in_range(climb_feed_mps2, -.5, .5) &&
           (!climb_power.flags || climb_power.permitted_mps == energy_guard.requested_mps) &&
           wing::valid_corridor_report(corridor, lateral_limit_mps2, lateral_mps2) &&
           wing::valid_energy_report(energy_guard) && wing::valid_flow_report(flow) &&
           lateral_limit_mps2 <= 5. * flow.bank_fraction &&
           climb_limit_mps2 <= 2. * flow.climb_fraction && in_range(lift_ratio, 0., 10.) &&
           in_range(forecast_lift_ratio, 0., lift_ratio) &&
           in_range(forecast_axial_mps, 0., 100.) && in_range(available_lift_mps2, 0., 80.) &&
           in_range(climb_limit_mps2, 0., 2.) && in_range(lateral_limit_mps2, 0., 5.) &&
           in_range(min_true_airspeed_mps, 0., 76.) &&
           in_range(airspeed_feedforward_mps2, -3., 3.) &&
           in_range(path_error_m, -200000., 200000.) &&
           in_range(path_course_rad, -wing::pi, wing::pi) && in_range(lateral_mps2, -5., 5.) &&
           in_range(yaw_rate_rad_s, -.11, .11) && in_range(path_curvature_per_m, -.02, .02) &&
           in_range(turn_curvature_per_m, -.02, .02) &&
           in_range(turn_gradient_per_m2, -.000027, .000027) &&
           (preview_half_width_m == 0. || in_range(preview_half_width_m, 60., 112.5)) &&
           in_range(roll_feedforward_rad_s, -.12, .12) && std::isfinite(energy_error_j_kg) &&
           std::isfinite(energy_rate_request_w_kg) && in_range(measured_rotor_fraction, -3., 3.) &&
           in_range(combined_support_fraction, -4., 5.) &&
           in_range(tilt_ceiling_rad, 0., F11_HALF_PI);
}

bool FlightPlan::geometry(OtRoute& route) const noexcept
{
    if (envelope && !envelope->valid())
        return false;
    if (count < 2 || count > waypoints.size() || (entry != Entry::Hover && entry != Entry::Cruise))
        return false;
    route = {};
    route.count = count;
    route.approach = approach;
    route.wind_speed_margin_mps = wind_speed_margin_mps;
    route.launch = launch;
    route.corridor = corridor;
    route.min_projected_support = min_projected_support;
    route.moment_floor = moment_floor;
    route.attitude_limits = attitude_limits;
    route.rate_schedule = rate_schedule;
    route.schedule_allocation = schedule_allocation;
    route.cruise_split = cruise_split;
    route.entry = entry == Entry::Hover ? OT_FROM_HOVER : OT_FROM_CRUISE;
    route.speed = cruise_ground_speed_mps;
    route.loiter_radius = final_orbit_radius_m;
    for (unsigned i = 0; i < count; ++i) {
        const auto& fix = waypoints[i];
        route.fix[i] = {fix.north_m, fix.east_m, fix.height_m, fix.turn_radius_m};
    }
    return true;
}

StartStatus FlightController::start(const Aircraft& aircraft, const FlightPlan& route,
                                    const Actuators& previous, FrameNumber first_frame,
                                    Microseconds first_release_us) noexcept
{
    if (active())
        return StartStatus::AlreadyActive;
    if (!valid_aircraft(aircraft))
        return StartStatus::InvalidAircraft;
    OtRoute geometry{};
    if (!route.geometry(geometry))
        return StartStatus::InvalidRoute;
    if (route.envelope && !route.envelope->admits(aircraft))
        return StartStatus::InvalidAircraft;

    const double starting_angle = previous.tilt_radians[0];
    if (!previous.valid_command() ||
        (route.entry == Entry::Hover ? starting_angle > .05 : starting_angle < 1.46))
        return StartStatus::InvalidPublication;

    const F11Actuators last = pack(previous);
    F11Pilot pilot{};
    if (f11_pilot_init(&pilot, &geometry, &last, first_frame) != OT_PLAN_OK)
        return StartStatus::InvalidRoute;
    RotorDirector rotor{};
    if (!rotor.start(route.rotor, pilot.plan, aircraft))
        return StartStatus::InvalidProcedure;

    pilot_ = pilot;
    rotor_ = rotor;
    aircraft_ = aircraft;
    envelope_ = route.envelope;
    last_envelope_ = {};
    air_monitor_ = {};
    next_release_us_ = first_release_us;
    history_ = {};
    return StartStatus::Ready;
}

LaneHealth FlightController::qualify(const SensorFrame& frame, unsigned lane) const noexcept
{
    const auto& sample = frame.lanes[lane];
    if (!sample.qualified)
        return LaneHealth::Unqualified;
    if (sample.frame != frame.number)
        return LaneHealth::WrongFrame;

    // Unsigned modular ages also reject future timestamps. A navigation
    // sample must advance. The slower pressure and position buses may hold
    // their last reading, but never go backwards or exceed their age limit.
    const auto now = frame.release_us;
    const auto nav = sample.navigation.time_us;
    const auto air = sample.air.time_us;
    const auto feedback = sample.readback_time_us;
    if (now - nav > max_navigation_age_us)
        return LaneHealth::StaleNavigation;
    if (now - air > max_air_age_us)
        return LaneHealth::StaleAirData;
    if (sample.air.wind_time_us && now - *sample.air.wind_time_us >= 0x80000000u)
        return LaneHealth::InvalidAirData;
    if (now - feedback > max_readback_age_us)
        return LaneHealth::StaleReadback;

    const auto& previous = history_[lane];
    if (!previous.valid)
        return LaneHealth::Available;
    constexpr Microseconds half_range = 0x80000000u;
    if (nav == previous.navigation_us || nav - previous.navigation_us >= half_range)
        return LaneHealth::RepeatedNavigation;
    if (air - previous.air_us >= half_range)
        return LaneHealth::ReversedAirData;
    if (feedback - previous.readback_us >= half_range)
        return LaneHealth::ReversedReadback;
    if (feedback == previous.readback_us &&
        (sample.measured.tilt_radians != previous.readback.tilt_radians ||
         sample.measured.thrust_newtons != previous.readback.thrust_newtons ||
         sample.measured.surface_radians != previous.readback.surface_radians ||
         (envelope_ && sample.hottest_winding_c != previous.hottest_winding_c)))
        return LaneHealth::ChangedReadback;
    return LaneHealth::Available;
}

EnvelopeReport FlightController::envelope_for(const SensorFrame& frame, unsigned lanes) const noexcept
{
    auto next = assess_envelope(*envelope_, aircraft_, frame, lanes, unpack(pilot_.previous));
    if (!next.allowed() || next.hold() || !last_envelope_.hold())
        return next;

    // A warning clears only after three new clear observations from each
    // admitted lane. A held packet does not advance the count. Each lane
    // has its own clock, so staggered buses can complete independently.
    constexpr unsigned required = 3u;
    for (unsigned i = 0; i < lane_count; ++i) {
        const unsigned bit = 1u << i;
        if (!(lanes & bit))
            continue;
        const unsigned prior = last_envelope_.clear_samples[i];
        next.clear_samples[i] = reused_readback(frame, i) ? prior : std::min(required, prior + 1u);
        if (next.clear_samples[i] < required)
            next.limiting_lanes |= bit;
    }
    if (next.limiting_lanes) {
        next.reasons |= AwaitingClearance;
        next.max_tilt_rad = std::min(next.max_tilt_rad, pilot_.previous.tilt[0]);
        next.positive_load_g = 1.;
        if (next.min_tilt_rad > next.max_tilt_rad)
            next.reasons |= NoIntersection;
    }
    return next;
}

bool FlightController::confirms_envelope(const SensorFrame& frame,
                                         const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out))
        return false;
    if (!envelope_)
        return out.envelope == EnvelopeReport{};
    unsigned timed = 0u;
    for (unsigned i = 0; i < lane_count; ++i)
        if (qualify(frame, i) == LaneHealth::Available)
            timed |= 1u << i;
    auto monitor = air_monitor_;
    const auto air = monitor.inspect(frame, aircraft_, timed, pilot_.quarantine);
    if (!air.accepted())
        return false;
    const auto expected = envelope_for(frame, air.usable_lanes);
    return expected == out.envelope && permitted(expected, out) &&
           expected.constrained_stations == out.capped_stations;
}

bool FlightController::confirms_reload(const SensorFrame& frame, const FlightOutput& out,
                                       bool repeated) const noexcept
{
    if (out.selected_lane >= lane_count)
        return false;
    const auto& sample = frame.lanes[out.selected_lane];
    const double roll = observed_bank(estimate(sample, aircraft_, frame.release_us));
    const auto limits = frame.thrust_limits ? frame.thrust_limits->encode() : F11ThrustLimits{};
    const auto& control = pilot_.lane[out.selected_lane].control;
    OtReloadReport observation{};
    return observe_reload(estimate(sample, aircraft_, frame.release_us), pilot_.previous, control,
                          limits, roll, repeated, observation) &&
           same_reload_observation(out.wing.reload, observation);
}

bool FlightController::reviewable(const SensorFrame& frame, const FlightOutput& out) const noexcept
{
    const auto& plan = pilot_.plan;
    if (check_epoch(frame.number, frame.release_us) != FrameStatus::Accepted ||
        out.frame != frame.number || out.selected_lane >= lane_count || out.voting_mask > 7u ||
        out.isolated_mask > 7u || !(out.voting_mask & (1u << out.selected_lane)) ||
        !(out.voting_mask & (out.voting_mask - 1u)) || (out.voting_mask & out.isolated_mask) ||
        plan.count > OT_MAX_LEGS || out.leg >= plan.count || out.route_phase > OT_HOLD)
        return false;
    unsigned fresh = 0u;
    for (unsigned i = 0; i < lane_count; ++i) {
        const unsigned bit = 1u << i;
        if (!(out.voting_mask & bit))
            continue;
        if (qualify(frame, i) != LaneHealth::Available)
            return false;
        if (!reused_readback(frame, i))
            fresh |= bit;
    }
    if (fresh != out.fresh_readback_mask)
        return false;
    double priority = 0.;
    if (plan.schedule_allocation && !out.moment_hold) {
        OtWingCommand wing{};
        wing.mode = out.mode;
        wing.flags = out.protection_flags;
        wing.blend = out.energy_weight;
        wing.lateral_blend = out.bank_weight;
        wing.heading_blend = out.heading_weight;
        priority = f11_surface_priority(estimate(frame.lanes[out.selected_lane], aircraft_,
                                                 frame.release_us), wing);
    }
    if (out.surface_priority != priority)
        return false;
    const unsigned carried = out.carried_readback_mask;
    if (carried && (carried != pilot_.pending_readback || out.voting_mask != pilot_.last_votes ||
                    out.voting_mask == 7u || (fresh | carried) != out.voting_mask ||
                    (fresh & carried) || !fresh || frame.request_return ||
                    out.route_phase > OT_LOITER || (out.protection_flags & OT_READBACK_HOLD)))
        return false;
    const unsigned evidence = fresh | carried;
    // Reconstruct the evidence from the committed timestamps, including
    // when the optional gain tables are disabled. Return has its own dwell.
    const bool hold = out.protection_flags & OT_READBACK_HOLD;
    if (hold && out.route_phase > OT_LOITER)
        return false;
    if (out.route_phase <= OT_LOITER &&
        (hold || out.envelope.hold() || !(evidence & (evidence - 1u)) ||
         !(fresh & (1u << out.selected_lane)))) {
        const auto& last = pilot_.lane[pilot_.last_selected].control.wing;
        if ((out.mode == OT_WING && last.mode != OT_WING) ||
            (out.launch.flags & OT_LAUNCH_ACQUIRED) || out.energy_weight > last.blend ||
            out.bank_weight > last.lateral_blend || out.heading_weight > last.heading_blend)
            return false;
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            if (out.command.tilt_radians[i] > pilot_.previous.tilt[i])
                return false;
        for (unsigned axis = 0; axis < 3u; ++axis)
            if (out.rates.schedule.issued.weight[axis] > pilot_.rate_history.weight[axis])
                return false;
    }
    return true;
}

// This check uses the post-vote bank. The route, command limits and
// original samples are separately checked against the pre-vote bank.
bool FlightController::confirms_feedback(const SensorFrame& frame,
                                         const FlightOutput& out) const noexcept
{
    if (!active() || frame.number != out.frame || pilot_.next != out.frame + 1u ||
        out.voting_mask != pilot_.last_votes || out.isolated_mask != pilot_.quarantine ||
        out.feedback.tracking_mask != (7u ^ pilot_.quarantine) ||
        pilot_.last_selected != out.selected_lane || out.selected_lane >= lane_count ||
        !(out.voting_mask & (1u << out.selected_lane)) || (out.voting_mask & pilot_.quarantine))
        return false;
    const auto command = pack(out.command);
    if (!m11_commands_equal(&pilot_.previous, &command))
        return false;
    const auto limits = frame.thrust_limits ? frame.thrust_limits->encode() : F11ThrustLimits{};
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& report = out.feedback.lane[i];
        if (!(out.feedback.tracking_mask & (1u << i))) {
            if (!empty_feedback(report))
                return false;
            continue;
        }
        const auto& control = pilot_.lane[i].control;
        const auto sample = estimate(frame.lanes[i], aircraft_, frame.release_us);
        const IssuedClimb climb{out.wing.energy_guard.permitted_mps, out.wing.climb_feed_mps2,
                                bool(out.voting_mask & (1u << i))};
        const MomentContext context{feedback_origin_, limits, pilot_.plan.min_projected_support,
                                    pilot_.plan.moment_floor};
        const auto moments = assess_moments(sample, context, command);
        if (!moments || !same_moments(*moments, report.moments) ||
            !same_wind_witness(report.wind, pilot_.lane[i].wind) ||
            report.wind.correction_rad_s != control.wing.wind_correction_rad_s ||
            control.moment_hold != unsigned(out.moment_hold) || control.rate.frame != out.frame ||
            control.wing.frame != out.frame ||
            !review_climb_vote(sample, control, feedback_origin_, limits,
                               pilot_.plan.min_projected_support, report.climb, climb) ||
            !review_issued_feedback(sample, command, control, report) ||
            !review_force_feedback(control, sample, feedback_origin_, limits, command,
                                   pilot_.plan.min_projected_support, report.force))
            return false;
    }
    const auto& issued = out.feedback.lane[out.selected_lane];
    return issued.residual[0] == out.residual_thrust_n &&
           issued.residual[1] == out.residual_torque_nm.forward &&
           issued.residual[2] == out.residual_torque_nm.right &&
           issued.residual[3] == out.residual_torque_nm.down;
}

bool FlightController::confirms_moments(const SensorFrame& frame,
                                        const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out) || out.mode >= OT_FALLBACK ||
        out.feedback.tracking_mask != (7u ^ out.isolated_mask))
        return false;
    const auto& plan = pilot_.plan;
    const auto& before = pilot_.lane[out.selected_lane].control.wing;
    const auto last_tilt = pilot_.previous.tilt[0];
    const bool outbound =
        out.mode == OT_ACCELERATE || out.mode == OT_TRANSFER || out.mode == OT_WING;
    const bool release =
        (out.launch.flags & OT_LAUNCH_ACQUIRED) || (out.wing.reload.flags & OT_RELOAD_RELEASE);
    if (out.moment_hold &&
        (plan.moment_floor.roll_nm == 0. || release || out.launch.stable_samples ||
         out.wing.reload.samples || out.energy_weight > before.blend ||
         out.bank_weight > before.lateral_blend || out.heading_weight > before.heading_blend ||
         (out.mode == OT_WING && before.mode != OT_WING) || out.wing.tilt_ceiling_rad > last_tilt ||
         out.command.tilt_radians[0] > last_tilt))
        return false;

    const auto limits = frame.thrust_limits ? frame.thrust_limits->encode() : F11ThrustLimits{};
    const MomentContext box{pilot_.previous, limits, plan.min_projected_support, plan.moment_floor};
    const auto command = pack(out.command);
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& reported = out.feedback.lane[i].moments;
        const unsigned bit = 1u << i;
        if (!(out.feedback.tracking_mask & bit)) {
            if (!same_moments(reported, {}))
                return false;
            continue;
        }
        const auto observed =
            assess_moments(estimate(frame.lanes[i], aircraft_, frame.release_us), box, command);
        if (!observed || !same_moments(*observed, reported))
            return false;
        if (!moment_short(reported))
            continue;
        if ((out.voting_mask & bit) && (release || (outbound && !out.moment_hold)))
            return false;
        if (i == out.selected_lane && (out.wing.reload.samples || out.launch.stable_samples))
            return false;
    }
    return true;
}

bool FlightController::confirms_vector(const SensorFrame& frame,
                                       const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out))
        return false;
    const auto& plan = pilot_.plan;
    const auto& r = out.thrust_vector;
    const bool limited = out.protection_flags & OT_VECTOR_LIMIT;
    const auto& lane = frame.lanes[out.selected_lane];
    const auto previous = unpack(pilot_.previous);
    const auto limits = frame.thrust_limits ? frame.thrust_limits->encode() : F11ThrustLimits{};
    if (!review_balance(estimate(lane, aircraft_, frame.release_us), pilot_.previous, limits,
                        pack(out.command), r, out.balance))
        return false;
    if (plan.min_projected_support == 0.)
        return !limited && same_vector_report(r, {});
    if (!valid_thrust_bounds(pilot_.previous, limits))
        return false;
    double available = 0.;
    unsigned capped = 0u;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double ceiling = thrust_upper_bound(pilot_.previous, limits, i);
        available += ceiling;
        if (ceiling < std::fmin(7000., previous.thrust_newtons[i] + F11_THRUST_STEP_N))
            capped |= 1u << i;
    }
    const unsigned binding =
        frame.thrust_limits ? frame.thrust_limits->binding_at(out.command) & capped : 0u;
    if (out.thrust_bound_n != available || out.capped_stations != capped ||
        out.binding_stations != binding)
        return false;
    OtRotorSupport rotor{};
    if (!rotor_support(estimate(lane, aircraft_, frame.release_us), pilot_.previous, rotor,
                       limits) ||
        out.wing.measured_rotor_fraction != rotor.measured_fraction ||
        out.wing.combined_support_fraction != rotor.combined_fraction ||
        out.wing.level_support_possible != bool(rotor.can_support) ||
        bool(out.protection_flags & OT_ROTOR_SHORTFALL) !=
            (!rotor.can_support || rotor.combined_fraction < plan.min_projected_support))
        return false;
    if (!out.command.follows(previous, out.mode) ||
        (frame.thrust_limits && frame.thrust_limits->exceeded_by(out.command)) ||
        r.allowed_tilt_rad != out.command.tilt_radians[0] || limited != vector_limited(r))
        return false;
    const bool returning = out.mode == OT_RELOAD || out.mode == OT_DECELERATE ||
                           (out.wing.reload.flags & OT_RELOAD_RELEASE);
    const double step = (returning ? maximum_return_tilt_rate : .34) * F11_DT;
    const double last = previous.tilt_radians[0];
    const double ceiling = out.wing.tilt_ceiling_rad;
    const bool hold =
        returning ||
        (out.protection_flags & (OT_ROTOR_SHORTFALL | OT_TRANSFER_PAUSED | OT_READBACK_HOLD));
    const bool stationary = out.mode == OT_ROTOR && out.route_phase == OT_HOLD &&
                            !out.wing.reload.flags && out.energy_weight == 0. &&
                            out.target_ground_speed_mps == 0. && out.target_climb_mps == 0.;
    // Reconstruct the raw support bounds for the rest of the claimed
    // ballot. A staged command may be below the floor during a recovery,
    // but cannot buy new forward travel with another lane's readback.
    for (unsigned i = 0; i < lane_count; ++i) {
        if (i == out.selected_lane || !(out.voting_mask & (1u << i)))
            continue;
        OtRotorSupport peer{};
        if (!rotor_support(estimate(frame.lanes[i], aircraft_, frame.release_us), pilot_.previous,
                           peer, limits) ||
            peer.can_support != rotor.can_support ||
            r.allowed_tilt_rad > std::fmax(peer.tilt_ceiling, last - step) + 1.e-12)
            return false;
        const bool low = !peer.can_support || peer.combined_fraction < plan.min_projected_support;
        if (low && !(out.protection_flags & OT_ROTOR_SHORTFALL))
            return false;
        if (!low && (out.protection_flags & OT_ROTOR_SHORTFALL) &&
            (out.voting_mask == 7u || (!returning && !stationary) ||
             (out.wing.reload.flags & OT_RELOAD_RELEASE)))
            return false;
    }
    if (!in_range(ceiling, 0., rotor.tilt_ceiling) ||
        std::abs(r.proposed_tilt_rad - last) > step + 1.e-12 ||
        r.proposed_tilt_rad > std::fmax(rotor.tilt_ceiling, last - step) + 1.e-12 ||
        r.allowed_tilt_rad > std::fmax(ceiling, last - step) + 1.e-12 ||
        (hold && (ceiling > last || r.proposed_tilt_rad > last)) ||
        ((r.flags & OT_VECTOR_HELD) && ceiling > r.allowed_tilt_rad))
        return false;
    const auto& before = pilot_.lane[out.selected_lane].control.wing;
    if (limited && !returning &&
        (!(in_range(out.energy_weight, 0., before.blend) &&
           in_range(out.bank_weight, 0., before.lateral_blend) &&
           in_range(out.heading_weight, 0., before.heading_blend)) ||
         (out.mode == OT_WING && before.mode != OT_WING)))
        return false;

    // Use the geometric tangent, not the wind-corrected heading or
    // lateral intercept. A selected moving tangent has its own course.
    if (out.route_phase < OT_BRAKE && !((out.selected_axes | out.rejoining_axes) & OT_LATERAL)) {
        const auto& nav = lane.navigation;
        OtTrackSample ground{.north = nav.position_m.north,
                             .east = nav.position_m.east,
                             .vn = nav.velocity_mps.north,
                             .ve = nav.velocity_mps.east,
                             .ground_speed = plan.speed,
                             .lateral_budget = 1.4};
        OtTrack path{};
        if (!ot_track(&plan.leg[out.leg].path, &ground, &path) ||
            path.course != out.wing.path_course_rad)
            return false;
    }
    const auto expected = assess_vector({.attitude = lane.navigation.attitude,
                                         .measured = lane.measured,
                                         .previous = previous,
                                         .allocated_thrust_n = out.command.thrust_newtons,
                                         .limits = frame.thrust_limits,
                                         .course_rad = out.wing.path_course_rad,
                                         .mass_kg = aircraft_.mass_kg,
                                         .wing_fraction = lane.air.wing_support_fraction,
                                         .floor_fraction = plan.min_projected_support,
                                         .proposed_tilt_rad = r.proposed_tilt_rad});
    return expected && same_vector_report(r, *expected);
}

bool FlightController::confirms_climb(const SensorFrame& frame,
                                      const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out) || !wing::valid_energy_report(out.wing.energy_guard))
        return false;
    const auto& guard = out.wing.energy_guard;
    const auto& budget = out.wing.climb_power;
    const double requested = out.target_climb_accel_mps2;
    const bool capped = budget.flags && guard.requested_mps + F11_DT * std::max(0., requested) >=
                                            budget.ceiling_mps;
    if (!in_range(requested, -.5, .5) ||
        out.wing.climb_feed_mps2 !=
            ((guard.history.held || capped) ? std::min(0., requested) : requested))
        return false;
    const auto sample = estimate(frame.lanes[out.selected_lane], aircraft_, frame.release_us);
    const auto& before = pilot_.lane[out.selected_lane].control;
    const bool fast = out.wing.measured_protection & OT_OVERSPEED;
    if ((out.wing.measured_protection & ~out.protection_flags) ||
        (out.mode == OT_WING && out.energy_weight > 0. && bool(guard.history.active) == fast))
        return false;
    const EnergyReference reference{.frame = out.frame,
                                    .measured_protection = out.wing.measured_protection,
                                    .target_height_m = out.target_height_m,
                                    .target_climb_mps = out.target_climb_mps,
                                    .target_tas_mps = out.target_true_airspeed_mps,
                                    .total_error_j_kg = out.wing.energy_error_j_kg,
                                    .requested_climb_mps =
                                        budget.flags ? budget.requested_mps : guard.requested_mps};
    if (!original_climb_matches(sample, before, reference))
        return false;
    const double bank = observed_bank(sample);
    const auto limits = frame.thrust_limits ? frame.thrust_limits->encode() : F11ThrustLimits{};
    return review_climb_power(sample, pilot_.previous, limits, pilot_.plan.min_projected_support,
                              out.mode, out.protection_flags, out.energy_weight, bank,
                              out.wing.airspeed_feedforward_mps2, out.wing.energy_guard,
                              out.wing.climb_power);
}

bool FlightController::reused_readback(const SensorFrame& frame, unsigned lane) const noexcept
{
    const auto& previous = history_[lane];
    return previous.valid && frame.lanes[lane].readback_time_us == previous.readback_us;
}

bool FlightController::confirms_rate(const SensorFrame& frame,
                                     const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out) || out.mode >= OT_FALLBACK ||
        out.feedback.tracking_mask != (7u ^ out.isolated_mask))
        return false;
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& feedback = out.feedback.lane[i];
        if (!(out.feedback.tracking_mask & (1u << i))) {
            if (!empty_feedback(feedback))
                return false;
            continue;
        }
        const auto sample = estimate(frame.lanes[i], aircraft_, frame.release_us);
        const bool repeated = reused_readback(frame, i);
        if (!review_rate_history(sample, pilot_.plan.rate_schedule, pilot_.rate_history, out.frame,
                                 out.moment_hold || out.envelope.hold(), repeated, feedback))
            return false;
        if (i == out.selected_lane &&
            !review_rate_demand(sample, pilot_.plan.rate_schedule, pilot_.rate_history,
                                pilot_.lane[i].control.rate, out, repeated))
            return false;
    }
    return true;
}

bool FlightController::confirms_attitude(const SensorFrame& frame,
                                         const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out))
        return false;
    const unsigned i = out.selected_lane;
    return review_attitude(estimate(frame.lanes[i], aircraft_, frame.release_us),
                           pilot_.lane[i].control, pilot_.attitude, pilot_.plan.attitude_limits,
                           out);
}

bool FlightController::confirms_wind(const SensorFrame& frame,
                                     const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out))
        return false;
    const bool heading_selected =
        (out.selected_axes & OT_LATERAL) && frame.selection.lateral == LateralMode::Heading;
    for (unsigned i = 0; i < lane_count; ++i) {
        if (!(out.voting_mask & (1u << i)))
            continue;
        const auto sample = estimate(frame.lanes[i], aircraft_, frame.release_us);
        const auto& before = pilot_.lane[i].control.wing;
        const auto& witness = out.feedback.lane[i].wind;
        if (!review_wind_vote(sample, before, witness, out, heading_selected,
                              i == out.selected_lane))
            return false;
    }
    return true;
}

bool FlightController::confirms_slip(const SensorFrame& frame,
                                     const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out))
        return false;
    const unsigned lane = out.selected_lane;
    const auto& m = frame.lanes[lane];
    const auto& h = history_[lane];
    const wing::SlipReview input{.frame = out.frame,
                                 .heading_blend = out.heading_weight,
                                 .lateral_mps2 = out.wing.lateral_mps2,
                                 .acceleration_mps2 = out.target_acceleration_mps2,
                                 .flags = out.protection_flags,
                                 .flow_limited = bool(out.wing.flow.limiting),
                                 .corridor_held = bool(out.wing.corridor.history.held),
                                 .repeated = h.valid && m.readback_time_us == h.readback_us,
                                 .wind_correction_rad_s = out.wing.wind_response.correction_rad_s};
    return wing::review_slip(estimate(m, aircraft_, frame.release_us), pilot_.lane[lane].control,
                             input, out.wing.slip);
}

bool FlightController::confirms_selection(const SensorFrame& frame,
                                          const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out) || (out.selected_axes & out.rejoining_axes) ||
        (out.selected_axes | out.rejoining_axes) > 7u)
        return false;
    const auto& choice = frame.selection;
    if (out.selected_axes) {
        unsigned requested = 0u;
        if (choice.lateral != LateralMode::Route)
            requested |= OT_LATERAL;
        if (choice.vertical != VerticalMode::Profile)
            requested |= OT_VERTICAL_AXIS;
        if (choice.speed != SpeedMode::Plan)
            requested |= OT_SPEED_AXIS;
        constexpr unsigned veto = OT_SELECTION_EXPIRED | OT_SELECTION_INVALID |
                                  OT_SELECTION_INHIBITED | OT_GATE_APPROACH |
                                  OT_SELECTION_LOW_AIRSPEED | OT_SELECTION_HIGH_AIRSPEED |
                                  OT_VERTICAL_PATH_LIMIT | OT_SELECTION_RELEASE_LIMIT;
        const auto& lane = pilot_.lane[out.selected_lane];
        const auto sample = estimate(frame.lanes[out.selected_lane], aircraft_, frame.release_us);
        if (requested != out.selected_axes ||
            frame.number - choice.issued_frame > OT_SELECTION_MAX_AGE ||
            (out.selection_flags & veto) || out.route_phase != OT_ENROUTE || out.launch.flags ||
            out.turn.flags || out.wind.status != OT_WIND_OFF ||
            !wing::cruise_authority(lane.control.wing, sample))
            return false;
    }
    // Managed turns, wind guidance and terminal braking own separate
    // profiles. A completed manual capture still owes its last step.
    if (out.turn.flags || out.wind.status != OT_WIND_OFF ||
        (out.route_phase != OT_ENROUTE && out.route_phase != OT_LOITER) || out.launch.flags)
        return true;
    const auto& prior = pilot_.lane[pilot_.last_selected].director;
    const unsigned active = out.selected_axes | out.rejoining_axes;
    if ((out.rejoining_axes & ~prior.axes) ||
        bool(out.rejoining_axes) != bool(out.selection_flags & OT_REJOINING))
        return false;
    // With bounded change of rate, integrating over dt leaves at most
    // half the rate-change limit times dt² beyond a constant-rate step.
    const auto reachable = [](double x, double dx, double y, double dy, double limit) {
        constexpr double eps = 1.e-10;
        const double delta = limit * F11_DT;
        const double travel = y - x;
        return std::abs(dy - dx) <= delta + eps &&
               std::abs(travel - dx * F11_DT) <= .5 * delta * F11_DT + eps &&
               std::abs(travel - dy * F11_DT) <= .5 * delta * F11_DT + eps;
    };
    if ((prior.axes | active) & OT_SPEED_AXIS) {
        const bool ramp = prior.axes & OT_SPEED_AXIS;
        const double speed = ramp ? prior.speed_mps : pilot_.plan.speed;
        const double accel = ramp ? prior.acceleration_mps2 : 0.;
        if (!in_range(out.target_ground_speed_mps, 38., 77.) ||
            !(std::abs(out.target_acceleration_mps2) <= speed_change_acceleration_mps2) ||
            !reachable(speed, accel, out.target_ground_speed_mps, out.target_acceleration_mps2,
                       speed_change_jerk_mps3))
            return false;
    }
    if ((prior.axes & active) & OT_VERTICAL_AXIS)
        return reachable(prior.height_m, prior.climb_mps, out.target_height_m,
                         out.target_climb_mps, .5);
    return true;
}

bool FlightController::confirms_turn(const SensorFrame& frame,
                                     const FlightOutput& out) const noexcept
{
    if (!reviewable(frame, out))
        return false;
    const auto& plan = pilot_.plan;
    const auto& lane = pilot_.lane[out.selected_lane];
    const auto& leg = plan.leg[out.leg];
    auto prior = lane.director;
    wing::inherit_director_reference(pilot_, prior);
    const bool monitored = plan.wind_speed_margin_mps > 0. && out.route_phase == OT_ENROUTE &&
                           !out.launch.flags && leg.initial_h == leg.final_h &&
                           lane.control.wing.mode == OT_WING && !lane.control.wing.returning;
    if (!monitored)
        return same_turn_report(out.turn, {});
    const auto& sample = frame.lanes[out.selected_lane];
    const auto& q = sample.navigation.attitude;
    const double bank = std::atan2(2. * (q.w * q.x + q.y * q.z), 1. - 2. * (q.x * q.x + q.y * q.y));
    const auto expected =
        wing::review_turn(plan, prior, estimate(sample, aircraft_, frame.release_us),
                          lane.control.wing, out.leg, bank);
    if (!expected || !same_turn_report(out.turn, expected->turn))
        return false;
    if (!out.turn.flags)
        return true;
    const auto& wind = sample.air.wind_mps;
    return out.wind.status == OT_WIND_OFF &&
           wing::valid_wind_report(out.wind, wind.north, wind.east, wind.down, out.target_climb_mps,
                                   out.target_ground_speed_mps, out.protection_flags) &&
           !out.selected_axes && out.rejoining_axes == expected->rejoining &&
           out.target_height_m == expected->height_m &&
           out.target_course_rad == expected->course_rad &&
           out.target_ground_speed_mps == out.turn.speed_mps &&
           out.target_acceleration_mps2 == out.turn.acceleration_mps2 &&
           out.target_climb_mps == expected->climb_mps &&
           out.target_climb_accel_mps2 == expected->climb_accel_mps2 &&
           (!turn_blocked(out.turn) || (out.protection_flags & OT_WIND_LIMIT));
}

FrameStatus FlightController::check_epoch(FrameNumber frame, Microseconds release_us) const noexcept
{
    if (!active())
        return FrameStatus::Inactive;
    if (frame != expected_frame())
        return FrameStatus::OutOfSequence;
    if (release_us - next_release_us_ > allowed_release_error_us &&
        next_release_us_ - release_us > allowed_release_error_us)
        return FrameStatus::OutsideReleaseWindow;
    return FrameStatus::Accepted;
}

Decision FlightController::update(const SensorFrame& frame, FlightOutput& output) noexcept
{
    // 1. Check against the original epoch. Accepted jitter must never
    // become cumulative scheduler drift.
    const FrameStatus epoch = check_epoch(frame.number, frame.release_us);
    if (epoch != FrameStatus::Accepted)
        return {.status = epoch};

    // 2. Admit each lane separately. One late bus does not age its peers.
    Decision decision{};
    F11PilotInput input{};
    input.frame = frame.number;
    input.brake = frame.request_return;
    unsigned capped = 0;
    if (frame.thrust_limits) {
        if (!frame.thrust_limits->reachable_from(unpack(pilot_.previous)))
            return {.status = FrameStatus::InvalidInput};
        input.thrust_limits = frame.thrust_limits->encode();
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            if (input.thrust_limits.upper_n[i] <
                std::fmin(7000., pilot_.previous.thrust[i] + F11_THRUST_STEP_N))
                capped |= 1u << i;
    }
    const auto& requested = frame.selection;
    input.selection = {
        .issued_frame = requested.issued_frame,
        .lateral = static_cast<unsigned>(requested.lateral),
        .vertical = static_cast<unsigned>(requested.vertical),
        .speed_mode = static_cast<unsigned>(requested.speed),
        .angle_rad = requested.angle_rad,
        .height_m = requested.height_m,
        .vertical_mps = requested.vertical_mps,
        .speed_mps = requested.speed_mps,
    };
    for (unsigned i = 0; i < lane_count; ++i) {
        decision.lanes[i] = qualify(frame, i);
        if (decision.lanes[i] != LaneHealth::Available)
            continue;
        input.valid |= 1u << i;
        if (reused_readback(frame, i))
            input.reused_feedback |= 1u << i;
        input.sample_frame[i] = frame.number;
        input.lane[i] = estimate(frame.lanes[i], aircraft_, frame.release_us);
    }

    // 3. Requiring the same pair throughout prevents a speed majority
    // from being combined with an incompatible load or wind majority.
    auto air = air_monitor_;
    decision.air = air.inspect(frame, aircraft_, input.valid, pilot_.quarantine);
    for (unsigned i = 0; i < lane_count; ++i) {
        const unsigned bit = 1u << i;
        if (!(input.valid & bit))
            continue;
        if (decision.air.lanes[i].reasons)
            decision.lanes[i] = LaneHealth::InvalidAirData;
        else if (!(decision.air.usable_lanes & bit) &&
                 decision.air.status != AirStatus::InsufficientData)
            decision.lanes[i] = LaneHealth::AirDataDisagreement;
    }
    if (!decision.air.accepted()) {
        decision.status = decision.air.status == AirStatus::InsufficientData
                              ? FrameStatus::InsufficientSensors
                              : FrameStatus::AirDataDisagreement;
        return decision;
    }
    input.valid = decision.air.usable_lanes;
    if (envelope_) {
        decision.envelope = envelope_for(frame, input.valid);
        if (!decision.envelope.allowed()) {
            decision.status = FrameStatus::EnvelopeRejected;
            return decision;
        }
        input.envelope = decision.envelope.limits();
    }

    // The forward route clock cannot advance during a departure hold.
    // Vertical procedure evidence must also support the final ballot.
    auto rotor = rotor_;
    if (!rotor.prepare(frame, input.valid & ~pilot_.quarantine, input.rotor, decision.rotor)) {
        decision.status = FrameStatus::InvalidInput;
        return decision;
    }

    // 4. The pilot advances each route and control loop on a tentative
    // image. A rejected vote cannot change the committed controller.
    F11PilotOutput result{};
    const auto previous = pilot_.previous;
    // A rejected envelope must not move the route, PID or contact history.
    auto staged = pilot_;
    decision.status = translate(f11_pilot_step(&staged, &input, &result));
    if (!decision.accepted())
        return decision;
    const auto proposed = publication(result);
    if (envelope_ && (!permitted(decision.envelope, proposed) ||
                      decision.envelope.constrained_stations != capped)) {
        decision.envelope.reasons |= CommandOutside;
        decision.status = FrameStatus::EnvelopeRejected;
        return decision;
    }
    pilot_ = staged;
    last_envelope_ = decision.envelope;
    feedback_origin_ = previous;

    // 5. Commit input history with the selected publication. Only callers
    // that received Accepted may forward this output to another component.
    for (unsigned i = 0; i < lane_count; ++i) {
        const unsigned bit = 1u << i;
        // Retain the newest admitted epoch even for a dissenting lane.
        // It cannot subsequently replace a held sample by an older one
        // during the isolation and requalification window.
        if (decision.air.timed_lanes & bit) {
            const auto& sample = frame.lanes[i];
            history_[i] = {true, sample.navigation.time_us, sample.air.time_us,
                           sample.readback_time_us, sample.measured, sample.hottest_winding_c};
        }
        if (!(input.valid & bit))
            continue;
        if (!(result.sensed & bit))
            decision.lanes[i] = LaneHealth::InvalidEstimate;
        else if (!(result.computed & bit))
            decision.lanes[i] = LaneHealth::ControlRejected;
        else if (result.quarantine & bit)
            decision.lanes[i] = LaneHealth::Isolated;
    }
    air_monitor_ = air;
    rotor.observe(result);
    rotor_ = rotor;
    output = proposed;
    output.envelope = decision.envelope;
    output.fresh_readback_mask = result.votes & ~input.reused_feedback;
    output.rotor = decision.rotor;
    if (frame.thrust_limits) {
        const auto& limits = *frame.thrust_limits;
        output.capped_stations = capped;
        output.binding_stations = limits.binding_at(output.command) & capped;
    }
    next_release_us_ += period_us;
    return decision;
}

void FlightController::reset() noexcept
{
    pilot_ = {};
    feedback_origin_ = {};
    aircraft_ = {};
    envelope_.reset();
    last_envelope_ = {};
    air_monitor_ = {};
    rotor_ = {};
    history_ = {};
    next_release_us_ = 0;
}
} // namespace opentriplex
