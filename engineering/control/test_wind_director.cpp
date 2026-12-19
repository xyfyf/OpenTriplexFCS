// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed samples at the boundaries between speed, route and wind control.
#include "FlightController.hpp"
#include "WindDirector.hpp"
#include "WindTriangle.hpp"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
constexpr double dt = .005;

void near(double a, double b)
{
    assert(std::abs(a - b) < 1.e-8);
}

struct Example {
    OtModeState state{};
    OtModeInput input{.ground = {.vn = 60., .ground_speed = 60., .lateral_budget = 1.4},
                      .distance_to_gate = 4000.,
                      .established = 1,
                      .min_tas_mps = 52.,
                      .wind_speed_margin_mps = 8.};
    OtSetpoint plan{.request = {.intent = OT_CRUISE, .path = {.kind = OT_LINE}},
                    .phase = OT_ENROUTE,
                    .altitude = 12.,
                    .speed = 60.};
    OtModeReport report{};
    OtSetpoint target{};

    bool credible(unsigned flags = 0) const
    {
        return wing::valid_wind_report(report.wind, input.ground.wind_n, input.ground.wind_e,
                                       input.wind_down, target.climb, target.speed, flags);
    }

    void step()
    {
        ++plan.request.frame;
        target = plan;
        input.selection.issued_frame = plan.request.frame;
        assert(ot_select_modes(&state, &input, &target, &report));
        assert(report.ground_speed_mps == target.speed);
        assert(credible(target.request.wind_blocked ? unsigned(OT_WIND_LIMIT) : 0u));
    }
};

void straight()
{
    Example sample;
    auto& wind = sample.report.wind;
    sample.step();
    assert(wind.status == OT_WIND_NOMINAL && !sample.state.wind_active);
    sample.input.ground.wind_n = -20.;
    sample.step();
    assert(wind.status == OT_WIND_ADJUSTING);
    near(wind.goal_mps, 57.);
    near(wind.planned_tas_mps, 80.);
    near(wind.goal_tas_mps, 77.);
    near(sample.target.acceleration, -.6 * dt);
    near(sample.target.speed, 60. - .3 * dt * dt);
    assert(!sample.report.selected && sample.state.wind_active);
    // Changing the raw sample must invalidate an old report even when
    // the entire suggested interval is inside the ordinary speed limits.
    sample.input.ground.wind_n = -19.;
    assert(!sample.credible());
    sample.step();
    near(sample.target.acceleration, -1.2 * dt);
    sample.input.ground.wind_n = 0.;
    sample.step();
    assert(wind.status == OT_WIND_RESUMING);
    near(sample.target.acceleration, -.6 * dt);

    Example tail;
    tail.input.ground.wind_n = 15.;
    tail.step();
    near(tail.report.wind.goal_mps, 67.);
    near(tail.target.acceleration, .6 * dt);
    near(tail.target.speed, 60. + .3 * dt * dt);
    tail.report.wind.goal_heading_rad += .1;
    assert(!tail.credible());
}

void speed_ownership()
{
    Example sample;
    sample.input.ground.wind_n = 15.;
    sample.state = {.axes = OT_SPEED_AXIS,
                    .height_m = 12.,
                    .speed_mps = 64.,
                    .acceleration_mps2 = .25,
                    .wind_active = 1};
    sample.input.distance_to_gate = 830.;
    sample.step();
    assert(sample.report.wind.status == OT_WIND_RESUMING);
    near(sample.target.acceleration, .25 - .6 * dt);
    assert(sample.target.speed > 64.);
    const double prior = sample.target.speed;
    sample.input.distance_to_gate = 2000.;
    sample.input.ground.wind_n = 0.;
    sample.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 62.};
    sample.step();
    assert(!sample.state.wind_active && sample.report.wind.status == OT_WIND_OFF);
    assert(sample.report.selected == OT_SPEED_AXIS && sample.target.speed > prior);
    near(sample.target.acceleration, .25 - 1.2 * dt);
    sample.input.selection = {};
    sample.step();
    assert(sample.report.rejoining == OT_SPEED_AXIS && !sample.state.wind_active);

    Example approach;
    approach.plan.phase = OT_BRAKE;
    approach.plan.request.intent = OT_INBOUND;
    approach.plan.speed = 37.;
    approach.input.ground.wind_n = 25.;
    approach.step();
    assert(approach.report.wind.status == OT_WIND_OFF && approach.target.speed == 37.);
    Example climb;
    climb.plan.climb = 1.;
    climb.input.ground.wind_n = 15.;
    climb.step();
    assert(!climb.state.wind_active && climb.target.climb == 1. && climb.target.speed == 60.);
}

void circle()
{
    Example sample;
    sample.plan.phase = OT_LOITER;
    sample.plan.request.path = {.kind = OT_ORBIT, .east = 3000., .radius = 3000.};
    sample.step();
    const auto& wind = sample.report.wind;
    near(wind.max_ground_mps, std::sqrt(1.25 * 3000.));
    sample.input.ground.wind_e = 23.;
    sample.step();
    // A feasible 65 m/s on a straight is above the orbit turn cap.
    assert(wind.status == OT_WIND_BLOCKED && sample.target.request.wind_blocked);
    assert(wind.constraints & static_cast<unsigned>(opentriplex::WindLimit::NoSpeedInterval));
    assert(!sample.credible() && sample.target.speed == 60. && wind.goal_mps == 0.);
    sample.input.established = 0;
    sample.step();
    assert(wind.status == OT_WIND_BLOCKED && sample.target.request.wind_blocked);
    sample.input.ground.wind_e = 0.;
    sample.step();
    assert(!sample.target.request.wind_blocked && wind.status == OT_WIND_OFF);
}

void interrupted_acceleration()
{
    for (double sign : {-1., 1.}) {
        Example sample;
        sample.input.ground.wind_n = 20.; // empty interval at the lift floor
        sample.state = {.axes = OT_SPEED_AXIS,
                        .speed_mps = 60.,
                        .acceleration_mps2 = sign * .0012,
                        .wind_active = 1u};
        sample.step();
        assert(sample.report.wind.status == OT_WIND_BLOCKED);
        const double released = 60. + sign * .0012 * .0012 / 1.2;
        near(sample.target.speed, released);
        assert(sample.target.acceleration == 0.);
        sample.step();
        near(sample.target.speed, released);
        assert(sample.target.acceleration == 0.);

        // Legal speed and acceleration separately, insufficient stopping
        // room jointly. Reject before clipping the proposed speed.
        sample.state.speed_mps = sign > 0. ? 74.999 : 40.001;
        sample.state.acceleration_mps2 = sign * .5;
        const auto before = sample.state;
        ++sample.plan.request.frame;
        assert(!ot_select_modes(&sample.state, &sample.input, &sample.plan, &sample.report));
        assert(sample.state.frame == before.frame && sample.state.speed_mps == before.speed_mps);
    }
}

void protection()
{
    Example sample;
    sample.input.ground.wind_n = 20.;
    sample.step();
    assert(sample.target.request.wind_blocked);
    sample.input.distance_to_gate = 830.;
    sample.input.established = 0;
    sample.step();
    assert(sample.report.wind.status == OT_WIND_BLOCKED && sample.target.request.wind_blocked);
    assert(sample.credible(OT_WIND_LIMIT));
    // The twentieth adverse observation comes from the speed interval,
    // even though the plain ground-track request has zero drift.
    OtWing state{.frame = sample.target.request.frame - 1u,
                 .started = 1,
                 .mode = OT_WING,
                 .poor = 19,
                 .blend = 1.,
                 .tas = 60.};
    OtWingInput input{
        .request = sample.target.request,
        .track = {.vn = 80., .wind_n = 20., .ground_speed = 60., .lateral_budget = 1.4},
        .altitude = 12.,
        .airspeed = 60.,
        .height_sp = 12.,
        .density = 1.225,
        .mass = 2400.,
        .support = 1.,
        .tilt_min = 1.55,
        .tilt_max = 1.55,
        .tilt_command = 1.55};
    OtWingCommand out{};
    assert(ot_wing_step(&state, &input, &out));
    assert(out.mode == OT_RELOAD && (out.flags & OT_WIND_LIMIT) && (out.flags & OT_RETURN_LATCH));
    assert(!(out.track.flags & OT_WIND_LIMIT) && !(out.flags & OT_FRAME_GAP));
}

void invalid()
{
    Example sample;
    sample.step();
    const auto old = sample.state;
    sample.input.wind_speed_margin_mps = std::numeric_limits<double>::quiet_NaN();
    ++sample.plan.request.frame;
    auto original = sample.plan;
    assert(!ot_select_modes(&sample.state, &sample.input, &sample.plan, &sample.report));
    assert(sample.state.frame == old.frame && sample.plan.speed == original.speed);
    OtRoute bad{.count = 2, .entry = OT_FROM_CRUISE, .speed = 60., .wind_speed_margin_mps = 12.1};
    bad.fix[0].height = bad.fix[1].height = 12.;
    bad.fix[1].north = 4200.;
    OtPlan output{};
    assert(ot_plan(&bad, &output) == OT_PLAN_INPUT);
}
} // namespace

int main()
{
    straight();
    speed_ownership();
    circle();
    interrupted_acceleration();
    protection();
    invalid();
}
