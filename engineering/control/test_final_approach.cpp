// SPDX-License-Identifier: GPL-3.0-or-later
// Analytic checks at entry, at a sampled instant and at the stop.
#include "FinalApproach.hpp"
#include "FlightController.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using namespace opentriplex;

namespace
{
constexpr double speed = 60.;
constexpr double length = 4200.;
constexpr auto policy = example_approach;

void near(double a, double b)
{
    assert(std::abs(a - b) <= 1.e-8);
}

OtRoute route()
{
    OtRoute path{.count = 2, .entry = OT_FROM_CRUISE, .speed = speed, .approach = policy};
    path.fix[0].height = path.fix[1].height = 12.;
    path.fix[1].north = length;
    return path;
}

void analytical_stop()
{
    auto stop = stopping_distance(policy, speed);
    assert(stop);
    near(stop->motion_m, 1590.);
    near(stop->response_m, 30.);
    near(stop->total_m + hover_capture_m, 1621.);
    near(stop->increase_s, 3.);
    near(stop->release_s, 3.);
    near(stop->steady_s, 47.);
    stop = stopping_distance(policy, 1.6);
    assert(stop);
    near(stop->peak_mps2, .8);
    near(stop->increase_s, 2.);
    near(stop->release_s, 2.);
    near(stop->steady_s, 0.);
    near(stop->motion_m, 3.2);
    // At 1.8 m/s and 1.2 m/s², all remaining speed is needed to
    // release braking with jerk 0.4 m/s³. Travel is 1.8 m.
    stop = stopping_distance(policy, 1.8, 1.2);
    assert(stop);
    near(stop->motion_m, 1.8);
    near(stop->increase_s, 0.);
    near(stop->steady_s, 0.);
    assert(!stopping_distance(policy, 1.79, 1.2));
    assert(!stopping_distance(policy, -1.));
    assert(!stopping_distance({}, speed));
    assert(!stopping_distance(policy, std::numeric_limits<double>::infinity()));

    OtPlan plan{};
    auto path = route();
    assert(ot_plan(&path, &plan) == OT_PLAN_OK);
    const auto early = stopping_distance(policy, speed + policy.speed_margin_mps);
    assert(early);
    near(plan.braking_distance, early->total_m + hover_capture_m);
    near(plan.leg[0].climb_end + plan.braking_distance, length);
    path.fix[1].north = plan.braking_distance + 20.;
    assert(ot_plan(&path, &plan) == OT_PLAN_LENGTH);
    path = route();
    path.loiter_radius = 3200.;
    assert(ot_plan(&path, &plan) == OT_PLAN_INPUT);
    path = route();
    path.approach.jerk_mps3 = 0.;
    assert(ot_plan(&path, &plan) == OT_PLAN_INPUT);
    path.approach = {};
    assert(ot_plan(&path, &plan) == OT_PLAN_OK);
    near(plan.braking_distance, 1590.);
}

void single_steps()
{
    OtApproachState state{};
    OtApproachReport report{};
    ApproachPoint point{60., 1621.1, 60., 0.};
    assert(update_approach(policy, point, state, report));
    assert(report.flags == OT_APPROACH_MONITORING && !state.active);
    point.along_mps = 62.;
    assert(update_approach(policy, point, state, report));
    assert(state.active && state.restricted && (report.flags & OT_APPROACH_RESERVE_USED));
    assert(report.stopping_m > point.remaining_m && report.reference_speed_mps == speed);
    point.elapsed_s = .005;
    point.remaining_m -= .31;
    assert(update_approach(policy, point, state, report));
    near(report.jerk_mps3, .4);
    near(report.braking_mps2, .002);
    near(report.reference_speed_mps, 60. - .000005);
    assert((report.flags & OT_APPROACH_MAX_BRAKE) && report.measured_braking_mps2 == 0.);
    point.along_mps = 61.98;
    assert(update_approach(policy, point, state, report));
    assert(report.measured_braking_mps2 > 0. && report.measured_braking_mps2 <= .002);
    auto extra = state;
    auto short_room = state;
    point.remaining_m = 2000.;
    point.along_mps = 60.;
    assert(update_approach(policy, point, extra, report));
    assert(extra.braking_mps2 < state.braking_mps2);
    point.remaining_m = 1500.;
    assert(update_approach(policy, point, short_room, report));
    assert(short_room.braking_mps2 > state.braking_mps2);
    assert(report.flags & OT_APPROACH_RESTRICTED);
    const double previous = state.speed_mps;
    point.elapsed_s = 0.;
    assert(!update_approach(policy, point, state, report));
    near(previous, state.speed_mps);
    point.elapsed_s = .005;
    point.remaining_m = std::numeric_limits<double>::quiet_NaN();
    assert(!update_approach(policy, point, state, report));
    report.margin_m += 1.;
    assert(!valid_approach_report(report));
}

void release_edge()
{
    OtApproachState edge{
        .active = 1, .speed_mps = std::nextafter(.000005, 1.), .braking_mps2 = .002};
    OtApproachReport last{};
    assert(update_approach(policy, {.8, .5, speed, .005}, edge, last));
    assert(edge.speed_mps == 0. && edge.braking_mps2 == 0.);

    // Finite surplus distance cannot leave a microscopic coasting
    // reference blocking entry to the hover position loop.
    edge = {.active = 1, .speed_mps = .000005001, .braking_mps2 = .002};
    for (unsigned i = 0; i < 2; ++i) {
        assert(update_approach(policy, {0., 2., speed, .005}, edge, last));
        assert(std::abs(last.jerk_mps3) <= policy.jerk_mps3 + 1.e-9);
    }
    assert(edge.speed_mps == 0. && edge.braking_mps2 == 0.);
    // Check complete and partial releases at a range of time intervals.
    for (double dt : {.005, .01, .1, .5, 1.}) {
        for (double braking : {.00001, .001, .002, .003, .1, .5, 1., 1.2}) {
            const double v = .5 * braking * braking / policy.jerk_mps3;
            OtApproachState state{
                .active = 1, .speed_mps = v, .braking_mps2 = braking, .last_along_mps = v};
            OtApproachReport result{};
            assert(update_approach(policy, {v, 0., speed, dt}, state, result));
            const double next = std::max(0., braking - policy.jerk_mps3 * dt);
            near(state.braking_mps2, next);
            near(state.speed_mps, .5 * next * next / policy.jerk_mps3);
            assert(state.speed_mps >= 0. && state.speed_mps <= v);
            assert(stopping_distance(policy, state.speed_mps, state.braking_mps2));
        }
    }
}

void pause_and_resume()
{
    OtApproachState state{};
    OtApproachReport report{};
    ApproachPoint p{
        .along_mps = speed, .remaining_m = 1700., .plan_speed_mps = speed, .pause_braking = true};
    assert(update_approach(policy, p, state, report));
    assert(report.flags == OT_APPROACH_MONITORING && !state.active);
    p.remaining_m = 1620.;
    assert(update_approach(policy, p, state, report));
    assert(state.active && !state.restricted && (report.flags & OT_APPROACH_PAUSED));
    near(report.reference_speed_mps, speed);
    near(report.braking_mps2, 0.);

    // A compatible peer can request the same release. The local speed,
    // braking and physical stopping demand are still the only inputs.
    state = {.active = 1, .speed_mps = 20., .braking_mps2 = .8, .last_along_mps = 20.};
    p = {.along_mps = 20.,
         .remaining_m = 30.,
         .plan_speed_mps = speed,
         .elapsed_s = .005,
         .pause_braking = true,
         .pause_by_peer = true};
    assert(update_approach(policy, p, state, report));
    assert((report.flags & OT_APPROACH_PAUSED) && (report.flags & OT_APPROACH_PEER_PAUSE));
    assert(!(report.flags & OT_APPROACH_MAX_BRAKE));
    near(report.braking_mps2, .798);
    near(report.jerk_mps3, -.4);
    near(report.reference_speed_mps, 20. - .005 * .799);
    assert(report.shortage_samples == 1u && !state.restricted);
    const auto prior = state;
    p.pause_braking = false;
    assert(!update_approach(policy, p, state, report));
    assert(state.speed_mps == prior.speed_mps && state.shortage_samples == 1u);
    p.pause_by_peer = false;
    assert(update_approach(policy, p, state, report));
    assert(!(report.flags & (OT_APPROACH_PAUSED | OT_APPROACH_PEER_PAUSE)));
    near(report.braking_mps2, .8);
    near(report.jerk_mps3, .4);

    // Only 2.5 ms are required to shed .001 m/s². The rest of the
    // frame is coasting. A full-frame trapezoid would double the loss.
    state = {.active = 1, .speed_mps = 10., .braking_mps2 = .001, .last_along_mps = 10.};
    p = {.along_mps = 10.,
         .remaining_m = 100.,
         .plan_speed_mps = speed,
         .elapsed_s = .005,
         .pause_braking = true};
    assert(update_approach(policy, p, state, report));
    near(state.speed_mps, 10. - .00000125);
    near(state.braking_mps2, 0.);
    near(report.jerk_mps3, -.2);
    const double coast = state.speed_mps;
    assert(update_approach(policy, p, state, report));
    assert(state.speed_mps == coast && report.jerk_mps3 == 0.);
}

void persistent_shortage()
{
    OtApproachState state{};
    OtApproachReport report{};
    ApproachPoint p{speed, 1600., speed, 0.};
    assert(update_approach(policy, p, state, report));
    near(report.motion_m, 1590.);
    near(report.stopping_m, 1620.);
    near(report.margin_m, -20.);
    // The response reserve is partly spent. The speed profile itself
    // still fits, so this is not an unreachable entry.
    assert(report.flags & OT_APPROACH_RESERVE_USED);
    assert(!(report.flags & OT_APPROACH_UNREACHABLE) && !state.restricted);
    auto late = OtApproachState{};
    p.remaining_m = 1589.;
    assert(update_approach(policy, p, late, report));
    assert(late.restricted && report.shortage_samples == 1u);
    assert((report.flags & OT_APPROACH_RESTRICTED) && (report.flags & OT_APPROACH_UNREACHABLE));

    // Fixed measurements isolate the evidence counter. A paused speed
    // command must not conceal a persistent measured shortfall.
    p.elapsed_s = .005;
    p.pause_braking = true;
    for (unsigned sample = 1; sample < approach_shortage_dwell; ++sample) {
        assert(update_approach(policy, p, state, report));
        assert((report.flags & OT_APPROACH_UNREACHABLE) &&
               !(report.flags & OT_APPROACH_RESTRICTED));
        assert(report.shortage_samples == sample && state.shortage_samples == sample);
    }
    auto gap = state, recovery = state;
    p.elapsed_s = .010;
    gap.braking_mps2 = gap.measured_braking_mps2 = .1;
    assert(update_approach(policy, p, gap, report));
    assert(report.measured_braking_mps2 == 0. && report.shortage_samples == 0u);
    assert((report.flags & OT_APPROACH_UNREACHABLE) && !gap.restricted);
    p.elapsed_s = .005;
    assert(update_approach(policy, p, gap, report));
    assert(report.shortage_samples == 1u && !gap.restricted);
    p.remaining_m = 1600.;
    assert(update_approach(policy, p, recovery, report));
    assert(report.shortage_samples == 0u && !recovery.restricted);
    assert((report.flags & OT_APPROACH_RESERVE_USED) && !(report.flags & OT_APPROACH_UNREACHABLE));
    p.remaining_m = 1589.;
    assert(update_approach(policy, p, state, report));
    assert(report.shortage_samples == 20u && state.restricted);
    assert(report.flags & OT_APPROACH_RESTRICTED);
    assert(update_approach(policy, p, state, report));
    assert(report.shortage_samples == 20u);
    p.remaining_m = 1600.;
    assert(update_approach(policy, p, state, report));
    assert((report.flags & OT_APPROACH_RESTRICTED) && !(report.flags & OT_APPROACH_UNREACHABLE));
    assert(!report.shortage_samples && state.restricted);
}

void captured_hover()
{
    OtApproachState state{.active = 1,
                          .speed_mps = .000005,
                          .braking_mps2 = .002,
                          .last_along_mps = .8,
                          .shortage_samples = 19};
    OtApproachReport report{};
    ApproachPoint p{.along_mps = .8,
                    .remaining_m = -.1,
                    .plan_speed_mps = speed,
                    .elapsed_s = .005,
                    .pause_braking = true};
    assert(update_approach(policy, p, state, report));
    assert(state.speed_mps == 0. && state.braking_mps2 == 0.);
    assert(!(report.flags & (OT_APPROACH_UNREACHABLE | OT_APPROACH_PAUSED)));
    assert(!state.restricted && !report.shortage_samples);
    p.along_mps = 0.;
    state.hold_acceleration_mps2 = -.1;
    assert(update_approach(policy, p, state, report));
    assert(!state.restricted && !report.shortage_samples && state.hold_acceleration_mps2 == -.1);
    auto fast = state;
    p.along_mps = 1.26;
    assert(update_approach(policy, p, fast, report));
    assert(fast.restricted && (report.flags & OT_APPROACH_UNREACHABLE));
    p.along_mps = 0.;
    p.remaining_m = -3.1;
    assert(update_approach(policy, p, state, report));
    assert(state.restricted && (report.flags & OT_APPROACH_OVERRUN));
}

void report_guards()
{
    OtApproachState state{
        .active = 1, .speed_mps = speed, .last_along_mps = speed, .shortage_samples = 19};
    OtApproachReport report{};
    ApproachPoint p{.along_mps = speed,
                    .remaining_m = 1589.,
                    .plan_speed_mps = speed,
                    .elapsed_s = .005,
                    .pause_braking = true,
                    .pause_by_peer = true};
    assert(valid_approach_report(report));
    report.shortage_samples = 1;
    assert(!valid_approach_report(report));
    assert(update_approach(policy, p, state, report));
    assert(valid_approach_report(report));
    for (unsigned flag : {OT_APPROACH_ACTIVE, OT_APPROACH_RESTRICTED, OT_APPROACH_UNREACHABLE,
                          OT_APPROACH_PAUSED, OT_APPROACH_MAX_BRAKE}) {
        auto bad = report;
        bad.flags ^= flag;
        assert(!valid_approach_report(bad));
    }
    auto bad = report;
    bad.shortage_samples++;
    assert(!valid_approach_report(bad));
    bad = report;
    bad.motion_m = bad.stopping_m + .1;
    assert(!valid_approach_report(bad));
    bad = report;
    bad.motion_m = std::numeric_limits<double>::quiet_NaN();
    assert(!valid_approach_report(bad));
    bad = report;
    bad.jerk_mps3 = .1;
    assert(!valid_approach_report(bad));
    bad = report;
    bad.gate_m = bad.stopping_m - .1;
    assert(!valid_approach_report(bad));
    state.restricted = 0;
    assert(!update_approach(policy, p, state, report));
    state.restricted = 1;
    state.shortage_samples++;
    assert(!update_approach(policy, p, state, report));
    assert(valid_approach_report(report));
}

void route_and_capture()
{
    const auto path = route();
    OtPlan plan{};
    assert(ot_plan(&path, &plan) == OT_PLAN_OK);
    OtCursor cursor{};
    OtPosition position{.frame = UINT32_MAX - 1, .vn = 60., .altitude = 12.};
    OtSetpoint output{};
    assert(ot_follow(&plan, &cursor, &position, &output));
    assert(output.phase == OT_ENROUTE && output.approach.flags == OT_APPROACH_MONITORING);
    ++position.frame;
    position.north = length - 1700.;
    const auto before = cursor;
    assert(ot_follow(&plan, &cursor, &position, &output) && output.phase == OT_ENROUTE);
    cursor = before;
    position.vn = 62.;
    assert(ot_follow(&plan, &cursor, &position, &output));
    assert(output.phase == OT_BRAKE && output.request.intent == OT_INBOUND);
    assert(output.approach.flags & OT_APPROACH_ACTIVE);
    assert(!(output.approach.flags & OT_APPROACH_RESTRICTED));
    near(output.remaining, 1700.);
    near(output.speed, speed);
    ++position.frame;
    position.north += .31;
    assert(ot_follow(&plan, &cursor, &position, &output));
    near(output.acceleration, -.002);
    near(output.progress + output.remaining, length);
    assert(cursor.frame == 0 && cursor.phase == OT_BRAKE);
    // A fixed sample near the release boundary. The velocity gate can
    // hold BRAKE at zero reference until actual speed permits hover.
    cursor.approach = {.active = 1, .speed_mps = .000005, .braking_mps2 = .002};
    position.north = length - .50;
    position.vn = .8;
    ++position.frame;
    auto direct = cursor;
    assert(ot_follow(&plan, &direct, &position, &output));
    assert(output.phase == OT_HOLD && output.acceleration == 0.);
    position.vn = 2.;
    assert(ot_follow(&plan, &cursor, &position, &output));
    assert(output.phase == OT_BRAKE && output.speed == 0. && output.acceleration == 0.);
    ++position.frame;
    position.vn = .8;
    assert(ot_follow(&plan, &cursor, &position, &output));
    assert(output.phase == OT_HOLD && output.request.intent == OT_VERTICAL);
    near(output.acceleration, .002);
    position.north = length + 4.;
    ++position.frame;
    assert(ot_follow(&plan, &cursor, &position, &output));
    assert((output.approach.flags & OT_APPROACH_RESTRICTED) &&
           (output.approach.flags & OT_APPROACH_OVERRUN));
    near(output.acceleration, 0.);
    // An explicit early return retains the separate tangent stop.
    cursor = before;
    position = {.frame = UINT32_MAX, .north = 120., .vn = 60., .altitude = 12., .brake = 1};
    assert(ot_follow(&plan, &cursor, &position, &output) && output.phase == OT_BRAKE);
    assert(!output.approach.flags && output.request.path.north == 120. && output.diverted);
}

void flight_controller()
{
    FlightPlan plan{
        .count = 2, .cruise_ground_speed_mps = speed, .entry = Entry::Cruise, .approach = policy};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = length, .height_m = 12.};
    SensorFrame frame{};
    Actuators previous{};
    previous.tilt_radians.fill(F11_HALF_PI);
    previous.thrust_newtons.fill(740.);
    previous.surface_radians[2] = previous.surface_radians[3] = .11;
    for (auto& lane : frame.lanes) {
        lane.qualified = true;
        lane.measured = previous;
        lane.navigation.position_m.down = -12.;
        lane.navigation.velocity_mps.north = speed;
        lane.navigation.attitude = {.w = std::cos(.065), .y = std::sin(.065)};
        lane.air = {.axial_speed_mps = speed * std::cos(.13),
                    .density_kg_m3 = 1.225,
                    .wing_support_fraction = .98};
    }
    FlightController controller;
    FlightOutput out{};
    assert(controller.start({.mass_kg = 2400.}, plan, previous, 0, 0) == StartStatus::Ready);
    assert(controller.update(frame, out).accepted());
    assert(out.approach.flags == OT_APPROACH_MONITORING && out.voting_mask == 7);
    frame.number = 1;
    frame.release_us = 5000;
    for (auto& lane : frame.lanes) {
        lane.frame = 1;
        lane.navigation.time_us = lane.air.time_us = lane.readback_time_us = 5000;
        lane.navigation.position_m.north = length - 1620.9;
    }
    assert(controller.update(frame, out).accepted());
    assert(out.route_phase == OT_BRAKE && out.mode == OT_RELOAD && out.returning);
    near(out.approach.gate_m, 1621.);
    assert(out.approach.flags & OT_APPROACH_ACTIVE);
}
} // namespace

int main()
{
    analytical_stop();
    single_steps();
    release_edge();
    pause_and_resume();
    persistent_shortage();
    captured_hover();
    report_guards();
    route_and_capture();
    flight_controller();
}
