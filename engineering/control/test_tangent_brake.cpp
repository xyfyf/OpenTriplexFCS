// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed observations and analytical joins. No vehicle or plant model.
#include "TangentBrake.hpp"
#include "Departure.hpp"
#include "FinalApproach.hpp"
#include "wing_internal.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <limits>

using namespace opentriplex;

namespace
{
void near(double actual, double expected, double tolerance = 1.e-9)
{
    assert(std::abs(actual - expected) <= tolerance);
}

struct Line {
    static constexpr double length = 3000.;
    OtPlan plan{};
    OtCursor cursor{};
    OtSetpoint target{};
    OtPosition point{.frame = UINT32_MAX, .vn = 40., .altitude = 12.};

    Line()
    {
        OtRoute route{.count = 2u, .entry = OT_FROM_CRUISE, .speed = 40.};
        route.fix[0].height = 12.;
        route.fix[1] = {.north = length, .height = 12.};
        assert(ot_plan(&route, &plan) == OT_PLAN_OK);
        assert(ot_follow(&plan, &cursor, &point, &target));
        assert(target.phase == OT_ENROUTE && !target.tangent.flags);
    }

    void observe(unsigned frames = 1u, wing::ApproachCrossing gate = wing::ApproachCrossing::Local)
    {
        point.frame += frames;
        assert(wing::follow(&plan, &cursor, &point, &target, gate, LaunchConstraint::Local));
        assert(valid_tangent_report(target.tangent));
        if (target.phase >= OT_BRAKE) {
            assert(target.tangent.flags & OT_TANGENT_ACTIVE);
            assert(target.tangent.remaining_m == target.remaining);
            assert(target.tangent.speed_mps == target.speed);
            assert(target.tangent.acceleration_mps2 + target.tangent.hold_acceleration_mps2 ==
                   target.acceleration);
            assert(!target.approach.flags);
        }
    }
};

void clock_gate()
{
    // Two compatible positions straddle the same entry gate. The voter
    // may decide the crossing but cannot substitute the peer's position.
    Line early;
    early.point.north = Line::length - early.plan.braking_distance - .12;
    early.observe(1, wing::ApproachCrossing::BeginBraking);
    assert(early.cursor.frame == 0u && early.target.phase == OT_BRAKE);
    near(early.target.progress, -.12);
    near(early.target.remaining, early.plan.braking_distance + .12);
    early.observe(1, wing::ApproachCrossing::WaitForBrake);
    assert(early.target.phase == OT_BRAKE && early.cursor.clock == 1u);

    Line late;
    late.point.north = Line::length - late.plan.braking_distance + .12;
    late.observe(1, wing::ApproachCrossing::WaitForBrake);
    assert(late.target.phase == OT_ENROUTE && !late.target.tangent.flags);
    late.observe();
    assert(late.target.phase == OT_BRAKE);
    near(late.target.progress, .12);
    near(late.target.remaining, late.plan.braking_distance - .12);

    Line outside;
    outside.point.north = 100.;
    outside.observe(1, wing::ApproachCrossing::BeginBraking);
    assert(outside.target.phase == OT_ENROUTE);
    outside.point.brake = 1u;
    outside.observe(1, wing::ApproachCrossing::WaitForBrake);
    assert(outside.target.phase == OT_BRAKE && outside.target.diverted);
}

void preserve_endpoint()
{
    Line line;
    line.point.north = Line::length - line.plan.braking_distance + .001;
    line.observe();
    assert(line.target.phase == OT_BRAKE && !line.target.diverted);
    const double anchor = line.cursor.anchor_n;
    // Exact original three-second ramp, sampled at one-second intervals.
    for (unsigned second = 1; second <= 3; ++second) {
        OtBrake nominal{};
        assert(ot_brake(40., 0., second, &nominal));
        line.point.north = anchor + nominal.distance;
        line.point.vn = nominal.speed;
        line.observe(200);
        assert(line.target.tangent.flags == OT_TANGENT_ACTIVE);
        assert(line.target.speed == nominal.speed);
        assert(line.target.acceleration == nominal.acceleration);
    }
    near(line.target.speed, 38.2);
    near(line.target.acceleration, -1.2);

    line.point.pause_braking = 1u;
    line.point.north = anchor + 118.4;
    line.observe();
    const auto& t = line.target.tangent;
    assert((t.flags & OT_TANGENT_PAUSED) && !(t.flags & OT_TANGENT_PEER_PAUSE));
    near(t.speed_mps, 38.2 - .005 * (1.2 + 1.197) / 2.);
    near(t.acceleration_mps2, -1.197);
    near(t.jerk_mps3, .6);
    line.point.pause_braking = 2u;
    line.point.north = anchor + 156.;
    line.observe(200);
    near(t.acceleration_mps2, -.597);
    assert(t.flags & OT_TANGENT_PEER_PAUSE);
    line.point.north = anchor + 193.;
    line.observe(200);
    near(t.speed_mps, 37.);
    assert(t.acceleration_mps2 == 0.);
    near(t.jerk_mps3, .597);
    assert(t.flags & OT_TANGENT_UNREACHABLE);
    line.point.north = anchor + 230.;
    line.observe(200);
    near(t.speed_mps, 37.);
    assert(t.jerk_mps3 == 0.);

    line.point.pause_braking = 0u;
    line.observe();
    assert((t.flags & OT_TANGENT_RESHAPED) && !(t.flags & OT_TANGENT_PAUSED));
    near(t.jerk_mps3, -.6);
    near(t.speed_mps, 37. - .5 * .6 * .005 * .005);
    assert(line.cursor.anchor_n == anchor);
    near(t.remaining_m, Line::length - line.point.north);
    assert(t.margin_m < 0.);
}

void selected_interruption()
{
    Line line;
    line.point.north = 120.;
    line.point.brake = 1u;
    line.point.pause_braking = 2u;
    line.observe();
    line.point.vn = 0.;
    line.point.ve = 48.;
    assert(ot_capture_return(&line.cursor, &line.point, wing::half_pi, 48., -.4, 12., .5,
                             &line.target));
    const auto& t = line.target.tangent;
    assert(t.flags & OT_TANGENT_PEER_PAUSE);
    assert(t.speed_mps == 48. && t.acceleration_mps2 == -.4 && t.jerk_mps3 == 0.);
    near(t.along_mps, 48.);
    OtBrake original{};
    assert(ot_brake(48., -.4, 0., &original));
    near(t.remaining_m, original.stop_distance);
    line.point.east = .24;
    line.observe();
    near(t.remaining_m, original.stop_distance - .24);
    near(t.jerk_mps3, .6);
    near(t.acceleration_mps2, -.397);
    assert(line.target.climb < .5 && line.target.climb > 0.);

    // A lost cursor cannot re-arm its original clock after a pause.
    auto corrupt = line.cursor;
    corrupt.tangent = {};
    ++line.point.frame;
    const auto previous = line.target;
    assert(!ot_follow(&line.plan, &corrupt, &line.point, &line.target));
    assert(corrupt.frame == line.cursor.frame && line.target.tangent.speed_mps == previous.speed);
}

struct Reference {
    TangentPoint p{};
    OtTangentState s{};
    OtTangentReport r{};

    Reference(double speed, double acceleration)
    {
        assert(ot_brake(speed, acceleration, 0., &p.nominal));
        p.along_mps = p.horizontal_mps = speed;
        p.remaining_m = p.nominal.stop_distance;
        p.pause_braking = 1u;
        step(0);
    }

    void step(unsigned frames = 1)
    {
        p.elapsed_frames = frames;
        assert(update_tangent_brake(p, s, r));
        assert(valid_tangent_report(r));
        p.holding = r.flags & OT_TANGENT_HOLD;
    }

    void reject()
    {
        OtTangentReport before{};
        OtTangentState state{};
        std::memcpy(&before, &r, sizeof r);
        std::memcpy(&state, &s, sizeof s);
        assert(!update_tangent_brake(p, s, r));
        assert(!std::memcmp(&before, &r, sizeof r));
        assert(!std::memcmp(&state, &s, sizeof s));
    }
};

void interrupted_acceleration()
{
    Reference launch(.3, .6);
    launch.step(200);
    near(launch.r.speed_mps, .6);
    near(launch.r.jerk_mps3, -.6);
    assert(launch.r.acceleration_mps2 == 0.);
    launch.p.pause_braking = 0;
    launch.p.along_mps = launch.p.horizontal_mps = 0.;
    launch.p.remaining_m = 2.;
    launch.step(200);
    near(launch.r.speed_mps, .4);
    near(launch.r.acceleration_mps2, -.4);
    launch.step(200);
    launch.step(200);
    assert(launch.r.flags & OT_TANGENT_HOLD);
    assert(launch.r.hold_acceleration_mps2 == 0.);

    // One jerk step after a zero-speed launch, and a selected brake
    // too strong to release before zero speed. Neither may reverse.
    Reference small(0., .003);
    small.step();
    near(small.r.speed_mps, .0000075);
    small.p.pause_braking = 0;
    small.step(200);
    assert(small.r.flags & OT_TANGENT_HOLD);
    Reference negative(.000001, -.3);
    negative.step();
    assert(negative.r.speed_mps == 0. && !(negative.r.flags & OT_TANGENT_HOLD));
    near(negative.r.acceleration_mps2, -.297);
    negative.step(200);
    assert(negative.r.flags & OT_TANGENT_HOLD);
    assert(!(negative.r.flags & OT_TANGENT_PAUSED));
    Reference strong(40., -2.4);
    strong.p.pause_braking = 0;
    strong.step(200);
    near(strong.r.acceleration_mps2, -1.8);
    near(strong.r.speed_mps, 37.9);
}

void bounded_recovery()
{
    // With zero initial acceleration, a trapezoidal stop covers
    // v/2 * (v/A + A/J). Invert at three independent test points.
    for (double jerk : {.4, .5, .6}) {
        Reference sample(40., 0.);
        sample.p.pause_braking = 0;
        sample.p.remaining_m = 20. * (40. / 1.2 + 1.2 / jerk);
        sample.step();
        near(sample.r.jerk_mps3, -jerk, .00005);
        assert(sample.r.flags & OT_TANGENT_RESHAPED);
    }
    // The published speed came from another voter. A good local clock
    // is still not allowed to skip a portion of its profile.
    Reference voter(40., 0.);
    voter.s.reshaped = 0;
    voter.p.pause_braking = 0;
    assert(ot_brake(40., 0., 10., &voter.p.nominal));
    voter.step();
    assert(voter.s.reshaped && voter.r.speed_mps > 39.99);

    // The two sides of the analytical zero-speed release boundary
    // must both terminate at zero, including rounding by one ULP.
    for (double speed : {std::nextafter(.3, 0.), .3, std::nextafter(.3, 1.)}) {
        Reference limit(speed, -.6);
        limit.step(100);
        near(limit.r.speed_mps, .075);
        limit.step(100);
        assert(limit.r.speed_mps == 0. && limit.r.acceleration_mps2 == 0.);
        assert(limit.r.flags & OT_TANGENT_HOLD);
    }
    Reference ceiling(72.5, 3.);
    ceiling.step(200);
    near(ceiling.r.speed_mps, 75.2);
    near(ceiling.r.acceleration_mps2, 2.4);
}

void reacquired_lane()
{
    // The previous publication is only 5 ms old, even when this
    // lane's last measurement was half a second ago.
    Line line;
    line.point.north = 100.;
    line.point.brake = line.point.pause_braking = 1u;
    line.observe();
    line.cursor.tangent.shortage_samples = 3u;
    line.point.published_reference = 1u;
    line.point.pause_braking = 0u;
    line.point.north = 180.;
    line.observe(100);
    const auto& t = line.target.tangent;
    assert(!t.shortage_samples && (t.flags & OT_TANGENT_UNREACHABLE));
    near(t.acceleration_mps2, -.003);
    near(t.speed_mps, 40. - .5 * .003 * .005);
    line.cursor.tangent.speed_mps = line.cursor.tangent.acceleration_mps2 = 0.;
    line.point.vn = 0.;
    line.point.north = 100. + line.plan.braking_distance - 4.;
    line.observe(100);
    assert(t.flags & OT_TANGENT_HOLD);
    near(t.hold_acceleration_mps2, .003);

    OtRoute route{.count = 2u, .entry = OT_FROM_CRUISE, .speed = 40., .approach = example_approach};
    route.fix[0].height = 12.;
    route.fix[1] = {.north = Line::length, .height = 12.};
    OtPlan plan{};
    assert(ot_plan(&route, &plan) == OT_PLAN_OK);
    for (unsigned pause : {0u, 1u}) {
        OtCursor cursor{.started = 1u,
                        .phase = OT_BRAKE,
                        .height = 12.,
                        .entry_speed = 40.,
                        .approach = {.active = 1u,
                                     .speed_mps = 40.,
                                     .braking_mps2 = .6,
                                     .last_along_mps = 40.2,
                                     .measured_braking_mps2 = .3,
                                     .shortage_samples = 3u}};
        OtPosition p{.frame = 100u,
                     .north = 2500.,
                     .vn = 40.,
                     .altitude = 12.,
                     .pause_braking = pause,
                     .published_reference = 1u};
        OtSetpoint target{};
        assert(ot_follow(&plan, &cursor, &p, &target));
        near(target.approach.braking_mps2, pause ? .598 : .602);
        assert(target.approach.flags & OT_APPROACH_UNREACHABLE);
        assert(!target.approach.shortage_samples && target.approach.measured_braking_mps2 == 0.);
        cursor.approach = {.active = 1u};
        cursor.phase = OT_HOLD;
        p.frame += 100u;
        p.vn = 0.;
        p.north = Line::length - 4.;
        assert(ot_follow(&plan, &cursor, &p, &target));
        near(target.acceleration, .002);
    }
    Line inactive;
    ++inactive.point.frame;
    for (unsigned invalid : {1u, 2u}) {
        inactive.point.published_reference = invalid;
        assert(!ot_follow(&inactive.plan, &inactive.cursor, &inactive.point, &inactive.target));
        assert(inactive.cursor.frame == UINT32_MAX && inactive.target.phase == OT_ENROUTE);
    }
}

void hover_and_room()
{
    Reference parked(0., 0.);
    assert(parked.p.holding && !(parked.r.flags & OT_TANGENT_PAUSED));
    parked.p.horizontal_mps = 1.26;
    parked.p.remaining_m = -1.5;
    parked.step();
    assert(parked.p.holding && !(parked.r.flags & OT_TANGENT_RESTRICTED));
    near(parked.r.hold_acceleration_mps2, -.003);
    parked.p.remaining_m = 2.;
    parked.step();
    near(parked.r.hold_acceleration_mps2, 0.);
    parked.p.remaining_m = -3.01;
    parked.step();
    assert((parked.r.flags & OT_TANGENT_OVERRUN) && (parked.r.flags & OT_TANGENT_RESTRICTED));
    parked.p.remaining_m = 0.;
    parked.step();
    assert(!(parked.r.flags & OT_TANGENT_OVERRUN) && (parked.r.flags & OT_TANGENT_RESTRICTED));

    TangentPoint p{.horizontal_mps = 1.26};
    OtTangentState s{};
    OtTangentReport r{};
    assert(update_tangent_brake(p, s, r) && !(r.flags & OT_TANGENT_HOLD));
    p.horizontal_mps = 1.25;
    p.elapsed_frames = 1u;
    p.defer_hold = true;
    assert(update_tangent_brake(p, s, r) && !(r.flags & OT_TANGENT_HOLD));
    p.defer_hold = false;
    assert(update_tangent_brake(p, s, r) && (r.flags & OT_TANGENT_HOLD));

    Reference deficit(60., 0.);
    near(deficit.r.stopping_m, 1560.);
    deficit.p.remaining_m = 1559.1;
    deficit.step();
    assert(!(deficit.r.flags & OT_TANGENT_UNREACHABLE));
    deficit.p.remaining_m = 1558.9;
    deficit.step();
    assert(deficit.r.shortage_samples == 1u && (deficit.r.flags & OT_TANGENT_UNREACHABLE));
    deficit.step(2);
    assert(!deficit.r.shortage_samples);
    for (unsigned i = 1; i < tangent_shortage_dwell; ++i) {
        deficit.step();
        assert(deficit.r.shortage_samples == i && !deficit.s.restricted);
    }
    deficit.step();
    assert(deficit.r.flags & OT_TANGENT_RESTRICTED);
    deficit.p.remaining_m = 1600.;
    deficit.step();
    assert(!deficit.r.shortage_samples && deficit.s.restricted);
    // A fast observation may dominate the reference's stopping demand.
    deficit.p.horizontal_mps = deficit.p.along_mps = 72.;
    deficit.step();
    near(deficit.r.stopping_m, 72. * 72. / 2.4);
}

void reject_damage()
{
    Reference sample(48., -.4);
    sample.step();
    auto invalid = sample.r;
    invalid.flags = 0;
    assert(!valid_tangent_report(invalid));
    invalid = sample.r;
    invalid.flags |= OT_TANGENT_HOLD;
    assert(!valid_tangent_report(invalid));
    invalid = sample.r;
    invalid.jerk_mps3 = -.6;
    assert(!valid_tangent_report(invalid));
    invalid = sample.r;
    invalid.stopping_m -= .1;
    invalid.margin_m = invalid.remaining_m - invalid.stopping_m;
    assert(!valid_tangent_report(invalid));
    invalid = sample.r;
    invalid.flags |= OT_TANGENT_UNREACHABLE;
    assert(!valid_tangent_report(invalid));
    invalid = sample.r;
    invalid.flags |= 1u << 20;
    assert(!valid_tangent_report(invalid));
    sample.p.elapsed_frames = 0;
    sample.reject();
    sample.p.elapsed_frames = 201;
    sample.reject();
    sample.p.elapsed_frames = 1;
    sample.p.pause_braking = 3;
    sample.reject();
    sample.p.pause_braking = 1;
    sample.p.holding = true;
    sample.reject();
    sample.p.holding = false;
    sample.s.hold_acceleration_mps2 = .1;
    sample.reject();
    sample.s.hold_acceleration_mps2 = 0.;
    sample.s.shortage_samples = tangent_shortage_dwell;
    sample.reject();
    sample.s.shortage_samples = 0;
    sample.p.remaining_m = std::numeric_limits<double>::quiet_NaN();
    sample.reject();
}
} // namespace

int main()
{
    clock_gate();
    preserve_endpoint();
    selected_interruption();
    interrupted_acceleration();
    bounded_recovery();
    reacquired_lane();
    hover_and_room();
    reject_damage();
}
