// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed input samples only. The director receives no aircraft model.
#include "FlightController.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double dt = .005;

struct Fixture {
    OtModeState state{};
    OtModeInput input{.ground = {.vn = 60., .ground_speed = 60., .lateral_budget = 1.4},
                      .distance_to_gate = 4000.,
                      .established = 1};
    OtSetpoint plan{.request = {.intent = OT_CRUISE, .path = {.kind = OT_LINE}},
                    .phase = OT_ENROUTE,
                    .altitude = 20.,
                    .speed = 60.};
    OtSetpoint target{};
    OtModeReport report{};

    void update(bool renew = true)
    {
        ++plan.request.frame;
        if (renew)
            input.selection.issued_frame = plan.request.frame;
        target = plan;
        assert(ot_select_modes(&state, &input, &target, &report));
        assert(report.height_m == target.altitude && report.climb_mps == target.climb);
        assert(report.ground_speed_mps == target.speed);
    }
};

void admission()
{
    Fixture f;
    f.update();
    assert(!f.report.flags && !f.report.selected && !f.report.rejoining);
    f.input.selection = {.lateral = OT_TRACK_SELECT, .angle_rad = .05};
    f.input.established = 0;
    f.update();
    assert(f.report.flags == OT_SELECTION_INHIBITED && f.target.request.path.kind == OT_LINE);
    f.input.established = 1;
    f.input.distance_to_gate = 800.;
    f.update();
    assert(f.report.flags == OT_GATE_APPROACH && !f.report.selected);
    f.input.distance_to_gate = 4000.;
    f.input.selection.angle_rad = std::numeric_limits<double>::quiet_NaN();
    f.update();
    assert(f.report.flags == OT_SELECTION_INVALID);
    f.input.selection.angle_rad = .05;
    f.input.ground.ve = 8.;
    f.update();
    assert(f.report.flags == OT_PATH_GUARD);
    f.input.ground.ve = 0.;
    f.update();
    assert(f.report.flags == OT_PATH_GUARD);
    f.input.selection = {};
    f.update();
    f.input.selection = {.lateral = OT_TRACK_SELECT, .angle_rad = .05};
    f.update();
    assert(f.report.selected == OT_LATERAL && f.target.request.path.kind == OT_TANGENT);
    const auto previous = f.state;
    const auto old = f.target;
    f.input.wind_down = INFINITY;
    assert(!ot_select_modes(&f.state, &f.input, &f.target, &f.report));
    assert(f.state.frame == previous.frame &&
           f.target.request.path.course == old.request.path.course);
    f.input.wind_down = 0.;
    assert(!ot_select_modes(&f.state, &f.input, &f.target, &f.report)); // a duplicate
    f.plan.request.frame += OT_SELECTION_MAX_AGE;
    f.update(false);
    assert(f.report.flags & OT_SELECTION_EXPIRED);
    assert(!f.report.selected);
}

void changing_speed_on_slope()
{
    for (double direction : {-1., 1.}) {
        Fixture f;
        f.plan.progress = 600.;
        f.plan.profile = {30. - direction * 10., 30. + direction * 10., 0., 1200.};
        f.plan.altitude = 30.;
        f.plan.climb = direction * 1.875;
        f.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 62.};
        f.update();
        assert(f.report.selected == OT_SPEED_AXIS && f.target.acceleration > 0.);
        const double slope = direction / 32.;
        assert(std::abs(f.target.climb - slope * f.target.speed) < 1.e-10);
        assert(std::abs(f.target.climb_accel - slope * f.target.acceleration) < 1.e-10);
        assert(f.state.climb_mps == f.target.climb);
        f.input.selection.speed_mps = 65.; // would require 2.03125 m/s
        f.update();
        assert(!f.report.selected && (f.report.flags & OT_VERTICAL_PATH_LIMIT));
        assert(f.target.climb == slope * f.target.speed);

        // A coupled TAS solution includes vertical speed and downwind.
        f.input.wind_down = 10.;
        f.input.selection = {.speed_mode = OT_TRUE_AIRSPEED,
                             .speed_mps = std::hypot(62., 10. + 62. * slope)};
        f.state = {.axes = OT_SPEED_AXIS, .speed_mps = 62.};
        f.update();
        assert(f.report.selected == OT_SPEED_AXIS);
        assert(std::abs(f.target.speed - 62.) < 1.e-9);
        assert(std::abs(f.target.climb - 62. * slope) < 1.e-9);
        assert(std::abs(f.target.acceleration) < 1.e-8);
        f.input.selection = {.vertical = OT_ALTITUDE_SELECT, .height_m = 32.};
        f.update();
        assert(f.report.selected == OT_VERTICAL_AXIS && f.target.altitude != f.plan.altitude);
        const auto saved = f.state;
        f.plan.profile.final_m = NAN;
        ++f.plan.request.frame;
        assert(!ot_select_modes(&f.state, &f.input, &f.plan, &f.report));
        assert(f.state.frame == saved.frame);
    }
}

void gate_reentry()
{
    Fixture f;
    f.state = {.axes = OT_SPEED_AXIS, .speed_mps = 75., .acceleration_mps2 = -1.2};
    f.input.ground.vn = 75.;
    f.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 40.};
    f.input.distance_to_gate = 1312.5; // 75 * (15 / 1.2 + 5)
    f.update();
    assert((f.report.flags & OT_GATE_APPROACH) && f.report.rejoining == OT_SPEED_AXIS);
    // The instantaneous recovery distance falls faster than the distance
    // travelled during deceleration. A held request must stay inhibited.
    f.input.distance_to_gate -= 75. * dt;
    f.update();
    assert((f.report.flags & OT_GATE_APPROACH) && !f.report.selected);
    f.input.selection = {};
    f.update();
    f.input.distance_to_gate = 4000.;
    f.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 40.};
    f.update();
    assert(f.report.selected == OT_SPEED_AXIS);
}

void corridor_overrides_rejoin()
{
    for (double side : {-1., 1.}) {
        Fixture f;
        f.input.selection = {.lateral = OT_TRACK_SELECT, .angle_rad = side * .20};
        f.input.ground.east = f.plan.cross_track = side * 39.;
        f.input.ground.ve = side * 1.5;
        f.state = {.axes = OT_LATERAL | OT_SPEED_AXIS,
                   .course_rad = side * .20,
                   .speed_mps = 61.,
                   .acceleration_mps2 = -.10};
        f.update();
        assert((f.report.flags & OT_PATH_GUARD) && f.report.rejoining == OT_SPEED_AXIS);
        assert(f.target.request.path.kind == OT_LINE && f.target.speed > 60.9);
        OtTrack command{};
        assert(ot_track(&f.target.request.path, &f.input.ground, &command));
        assert(command.lateral * side < 0.);

        Fixture climb;
        climb.input.selection = f.input.selection;
        climb.input.ground.east = climb.plan.cross_track = side * 20.6;
        climb.input.bank_rad = side * .15;
        climb.plan.request.corridor = {35., 1.5};
        climb.plan.climb_accel = .5;
        climb.update();
        assert((climb.report.flags & OT_PATH_GUARD) && !climb.report.selected);
    }
}

Fixture approaching_edge(double side)
{
    Fixture f;
    f.plan.request.frame = 100u;
    f.input.selection = {.issued_frame = 100u, .lateral = OT_TRACK_SELECT, .angle_rad = side * .2};
    f.input.ground.east = f.plan.cross_track = side * 39.;
    f.input.ground.ve = side * 1.5;
    f.state = {.frame = 100u,
               .axes = OT_LATERAL | OT_VERTICAL_AXIS | OT_SPEED_AXIS,
               .course_rad = side * .2,
               .height_m = 22.,
               .climb_mps = .30,
               .speed_mps = 61.,
               .acceleration_mps2 = -.10};
    return f;
}

void check_handoff(const Fixture& f, double side, bool retained = false)
{
    // A corridor intervention drops the stale lateral tangent. The
    // other two references advance exactly once from the last output.
    constexpr unsigned remaining = OT_VERTICAL_AXIS | OT_SPEED_AXIS;
    assert(f.report.flags & OT_PATH_GUARD);
    assert(f.report.selected == (retained ? remaining : 0u));
    assert(f.report.rejoining == (retained ? 0u : remaining));
    assert(bool(f.report.flags & OT_REJOINING) == !retained);
    assert(f.state.axes == remaining && f.target.request.path.kind == OT_LINE);
    assert(f.state.course_rad == f.report.course_rad && f.report.course_rad * side < 0.);
    OtTrack command{};
    assert(ot_track(&f.target.request.path, &f.input.ground, &command));
    assert(command.lateral * side < 0.);
    const double direction = retained ? 1. : -1.;
    const double climb = .30 + direction * .5 * dt;
    const double acceleration = -.10 + direction * .6 * dt;
    assert(std::abs(f.target.climb - climb) < 1.e-12);
    assert(std::abs(f.target.climb_accel - direction * .5) < 1.e-12);
    assert(std::abs(f.target.altitude - (22. + .5 * dt * (.30 + climb))) < 1.e-12);
    assert(std::abs(f.target.acceleration - acceleration) < 1.e-12);
    assert(std::abs(f.target.speed - (61. + .5 * dt * (-.10 + acceleration))) < 1.e-12);
    assert(f.state.height_m == f.target.altitude && f.state.climb_mps == f.target.climb);
    assert(f.state.speed_mps == f.target.speed &&
           f.state.acceleration_mps2 == f.target.acceleration);
}

void rejected_tangents()
{
    for (double side : {-1., 1.}) {
        auto released = approaching_edge(side);
        released.input.selection = {};
        released.update();
        check_handoff(released, side);
        assert(released.state.path_lock == OT_SELECTION_UNLOCKED);

        auto expired = approaching_edge(side);
        expired.input.selection.issued_frame -= OT_SELECTION_MAX_AGE;
        expired.update(false);
        check_handoff(expired, side);
        assert(expired.report.flags & OT_SELECTION_EXPIRED);

        auto inhibited = approaching_edge(side);
        inhibited.input.established = 0u;
        inhibited.update();
        check_handoff(inhibited, side);
        assert(inhibited.report.flags & OT_SELECTION_INHIBITED);

        auto invalid = approaching_edge(side);
        invalid.input.selection.angle_rad = std::numeric_limits<double>::quiet_NaN();
        invalid.update();
        check_handoff(invalid, side);
        assert(invalid.report.flags & OT_SELECTION_INVALID);

        auto gate = approaching_edge(side);
        gate.input.distance_to_gate = 200.;
        gate.update();
        check_handoff(gate, side);
        assert((gate.report.flags & OT_GATE_APPROACH) && gate.state.path_lock == OT_GATE_LOCK);
        gate.input.distance_to_gate = 4000.;
        gate.input.ground.east = gate.input.ground.ve = gate.plan.cross_track = 0.;
        gate.update();
        assert(!gate.report.selected && (gate.report.flags & OT_GATE_APPROACH));
        gate.input.selection = {};
        gate.update();
        assert(gate.state.path_lock == OT_SELECTION_UNLOCKED);

        // Explicit LNAV with two independently valid selections keeps
        // those axes. A separate TAS rejection must retain both reasons.
        auto lnav = approaching_edge(side);
        lnav.input.selection = {.lateral = OT_LNAV,
                                .vertical = OT_ALTITUDE_SELECT,
                                .speed_mode = OT_GROUND_SPEED,
                                .height_m = 30.,
                                .speed_mps = 64.};
        auto low = lnav;
        auto high = lnav;
        auto wind = lnav;
        lnav.update();
        check_handoff(lnav, side, true);
        assert(lnav.state.path_lock == OT_SELECTION_UNLOCKED);
        low.input.min_tas_mps = 55.;
        low.input.selection.speed_mps = 45.;
        low.update();
        check_handoff(low, side);
        assert(low.report.flags & OT_SELECTION_LOW_AIRSPEED);
        high.input.ground.wind_n = -10.;
        high.input.selection.speed_mps = 70.;
        high.update();
        check_handoff(high, side);
        assert(high.report.flags & OT_SELECTION_HIGH_AIRSPEED);
        wind.input.ground.wind_e = side * 30.;
        wind.update();
        check_handoff(wind, side);
        assert(wind.report.flags & OT_WIND_UNREACHABLE);

        // A rejected speed on a geometric climb must retain its
        // vertical-path reason and re-time the original slope just once.
        auto slope = approaching_edge(side);
        slope.state.axes = OT_LATERAL | OT_SPEED_AXIS;
        slope.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 65.};
        slope.plan.profile = {20., 40., 0., 1200.};
        slope.plan.progress = 600.;
        slope.plan.altitude = 30.;
        slope.plan.climb = 1.875;
        slope.update();
        assert((slope.report.flags & OT_PATH_GUARD) &&
               (slope.report.flags & OT_VERTICAL_PATH_LIMIT));
        assert(!slope.report.selected && slope.report.rejoining == OT_SPEED_AXIS);
        assert(slope.target.request.path.kind == OT_LINE);
        assert(std::abs(slope.target.acceleration + .103) < 1.e-12);
        assert(std::abs(slope.target.climb - slope.target.speed / 32.) < 1.e-12);
        assert(std::abs(slope.target.climb_accel - slope.target.acceleration / 32.) < 1.e-12);
    }
}

void rejoin_authority()
{
    for (double side : {-1., 1.}) {
        auto climb = approaching_edge(side);
        climb.input.ground.east = climb.plan.cross_track = side * 20.6;
        climb.input.ground.ve = 0.;
        climb.input.bank_rad = side * .15;
        climb.plan.request.corridor = {35., 1.5};
        climb.plan.request.corridor_path = climb.plan.request.path;
        climb.input.selection.vertical = OT_ALTITUDE_SELECT;
        climb.input.selection.height_m = 30.;
        // The route alone has room. This frame's selected upward
        // acceleration would use it, so the whole request is rejected.
        climb.update();
        check_handoff(climb, side);
        assert(climb.state.path_lock == OT_CORRIDOR_LOCK);

        auto safe = approaching_edge(side);
        safe.input.selection = {};
        safe.input.ground.east = safe.input.ground.ve = safe.plan.cross_track = 0.;
        auto held = safe;
        safe.update();
        assert(safe.target.request.path.kind == OT_TANGENT);
        assert((safe.report.rejoining & OT_LATERAL) && !(safe.report.flags & OT_PATH_GUARD));
        assert(std::abs(safe.report.course_rad - side * .2) <= dt / 60.);
        held.input.corridor_held = 1u;
        held.update();
        assert(held.target.request.path.kind == OT_LINE && (held.report.flags & OT_PATH_GUARD));
        assert(!(held.report.rejoining & OT_LATERAL) &&
               held.state.path_lock == OT_SELECTION_UNLOCKED);
    }
}

void retimed_capture()
{
    // At 20.83 m the original level-acceleration budget has 1.7 cm
    // left. Retiming this slope with the last speed ramp consumes it.
    for (const double side : {-1., 1.}) {
        auto base = approaching_edge(side);
        base.input.ground.east = base.plan.cross_track = side * 20.83;
        base.input.ground.ve = 0.;
        base.input.bank_rad = side * .15;
        base.plan.request.corridor = {35., 1.5};
        base.plan.request.corridor_path = base.plan.request.path;
        base.plan.profile = {20., 40., 0., 1200.};
        base.plan.progress = 600.;
        base.plan.altitude = 30.;
        base.plan.climb = 1.875;
        base.state.axes = OT_LATERAL | OT_SPEED_AXIS;
        base.state.speed_mps = 60.;
        base.state.acceleration_mps2 = 1.;

        auto safe = base;
        safe.state.acceleration_mps2 = 0.;
        safe.update();
        assert(safe.report.selected == OT_LATERAL && !(safe.report.flags & OT_PATH_GUARD));

        for (const auto& request : {OtSelection{}, base.input.selection,
                                    OtSelection{.speed_mode = OT_GROUND_SPEED, .speed_mps = 62.},
                                    OtSelection{.speed_mode = OT_GROUND_SPEED, .speed_mps = 65.}}) {
            auto f = base;
            f.input.selection = request;
            f.update();
            assert((f.report.flags & OT_PATH_GUARD) && f.target.request.path.kind == OT_LINE);
            assert(f.state.axes == OT_SPEED_AXIS);
            assert((f.state.path_lock == OT_CORRIDOR_LOCK) == (request.lateral == OT_TRACK_SELECT));
            assert(bool(f.report.flags & OT_VERTICAL_PATH_LIMIT) == (request.speed_mps == 65.));
            const bool retained = request.speed_mps == 62.;
            assert(bool(f.report.selected & OT_SPEED_AXIS) == retained);
            assert(bool(f.report.rejoining & OT_SPEED_AXIS) == !retained);
            const double acceleration = retained ? 1.003 : .997;
            assert(std::abs(f.target.acceleration - acceleration) < 1.e-12);
            assert(std::abs(f.target.speed - (60. + .5 * dt * (1. + acceleration))) < 1.e-12);
            assert(std::abs(f.target.climb_accel - acceleration / 32.) < 1.e-12);
        }
    }
}

void wind_triangle()
{
    Fixture heading;
    heading.input.ground.wind_e = 6.;
    heading.input.selection = {.lateral = OT_HEADING_SELECT};
    // Exactly north in air, a 6 m/s eastward drift on the ground.
    const double course = std::asin(6. / 60.);
    heading.state = {.axes = OT_LATERAL, .course_rad = course};
    heading.update();
    assert(std::abs(heading.report.course_rad - course) < 1.e-12);
    OtTrack guidance{};
    assert(ot_track(&heading.target.request.path, &heading.input.ground, &guidance));
    assert(std::abs(guidance.yaw) < 1.e-12);
    Fixture track;
    track.input.ground.wind_e = 6.;
    track.input.selection = {.lateral = OT_TRACK_SELECT};
    track.update();
    assert(track.report.course_rad == 0.);
    assert(ot_track(&track.target.request.path, &track.input.ground, &guidance));
    assert(std::abs(guidance.yaw + std::atan2(6., 60.)) < 1.e-12);
    track.input.ground.wind_e = 30.;
    track.input.selection.vertical = OT_ALTITUDE_SELECT;
    track.input.selection.height_m = 30.;
    track.update();
    assert(!track.report.selected && (track.report.flags & OT_WIND_UNREACHABLE));
    assert(track.target.altitude == 20. && track.target.climb == 0.);

    Fixture tas;
    tas.input.wind_down = 10.;
    tas.input.selection = {.vertical = OT_VERTICAL_SPEED,
                           .speed_mode = OT_TRUE_AIRSPEED,
                           .height_m = 40.,
                           .vertical_mps = 2.,
                           .speed_mps = 60.};
    const double horizontal = std::sqrt(60. * 60. - 12. * 12.);
    tas.state = {.axes = OT_VERTICAL_AXIS | OT_SPEED_AXIS,
                 .height_m = 20.,
                 .climb_mps = 2.,
                 .speed_mps = horizontal};
    tas.update();
    assert(tas.report.selected == (OT_VERTICAL_AXIS | OT_SPEED_AXIS));
    assert(std::abs(tas.target.acceleration) < 1.e-10);
    assert(std::abs(std::hypot(tas.target.speed, tas.target.climb + 10.) - 60.) < 1.e-10);
    // Infeasible combination must not leave the vertical channel engaged.
    tas.input.ground.wind_n = 25.;
    tas.update();
    assert(!tas.report.selected && (tas.report.flags & OT_WIND_UNREACHABLE));

    // The requested eastbound leg has a tailwind. Until the course slews
    // away from north, the aircraft is still flying into a headwind.
    for (const unsigned lateral : {OT_TRACK_SELECT, OT_HEADING_SELECT}) {
        Fixture turning;
        turning.input.ground.wind_n = -10.;
        turning.input.ground.wind_e = 5.;
        turning.input.selection = {.lateral = lateral,
                                   .speed_mode = OT_TRUE_AIRSPEED,
                                   .angle_rad = pi / 2.,
                                   .speed_mps = 60.};
        turning.update();
        assert(turning.report.selected == (OT_LATERAL | OT_SPEED_AXIS));
        assert(turning.report.flags & OT_COURSE_LIMITED);
        assert(std::abs(turning.target.acceleration + .6 * dt) < 1.e-12);
    }

    Fixture blocked;
    blocked.input.ground.wind_n = -19.;
    blocked.input.selection = {.lateral = OT_TRACK_SELECT,
                               .vertical = OT_ALTITUDE_SELECT,
                               .speed_mode = OT_TRUE_AIRSPEED,
                               .angle_rad = pi / 2.,
                               .height_m = 21.,
                               .speed_mps = 58.};
    // Eastbound is feasible, but TAS 58 would require 39 m/s now.
    blocked.update();
    assert(blocked.report.flags == OT_WIND_UNREACHABLE && !blocked.report.selected);
    assert(blocked.target.altitude == 20. && blocked.target.speed == 60.);
    assert(blocked.target.request.path.kind == OT_LINE);
}

void capture_and_resume()
{
    Fixture f;
    f.input.selection = {.vertical = OT_VERTICAL_SPEED,
                         .speed_mode = OT_GROUND_SPEED,
                         .height_m = 21.,
                         .vertical_mps = .8,
                         .speed_mps = 61.};
    double vertical = 0., speed = 60., accel = 0.;
    for (unsigned tick = 0; tick < 800; ++tick) {
        f.update();
        assert(std::abs(f.target.climb - vertical) <= .5 * dt + 1.e-12);
        assert(std::abs(f.target.speed - speed) <= 1.2 * dt + 1.e-12);
        assert(std::abs(f.target.acceleration - accel) <= .6 * dt + 1.e-12);
        assert(f.target.altitude >= 20. && f.target.altitude <= 21. + 1.e-8);
        assert(f.target.climb >= -1.e-8 && f.target.climb <= .8);
        vertical = f.target.climb;
        speed = f.target.speed;
        accel = f.target.acceleration;
    }
    assert(f.report.flags & OT_HEIGHT_CAPTURED);
    assert(f.target.altitude == 21. && vertical == 0. && speed == 61. && accel == 0.);
    f.input.selection = {};
    f.update();
    assert(f.report.rejoining == (OT_VERTICAL_AXIS | OT_SPEED_AXIS));
    assert(f.target.altitude > 20.99 && f.target.speed > 60.99);
    for (unsigned tick = 0; tick < 800; ++tick)
        f.update();
    assert(!f.report.selected && !f.report.rejoining && !f.report.flags);
    assert(f.target.altitude == 20. && f.target.speed == 60.);
    f.input.selection = {.vertical = OT_VERTICAL_SPEED, .height_m = 25., .vertical_mps = -.5};
    f.update();
    assert(f.report.flags == OT_SELECTION_INVALID && !f.report.selected);
}

void bounded_handoff()
{
    Fixture f;
    f.input.selection = {.lateral = OT_TRACK_SELECT};
    f.state = {.axes = OT_VERTICAL_AXIS | OT_SPEED_AXIS,
               .height_m = 20.,
               .climb_mps = .004,
               .speed_mps = 60.,
               .acceleration_mps2 = .005};
    f.update();
    // Comparing the plan against an already slewed reference would allow
    // two increments in one frame. Use the previous output as the datum.
    assert(std::abs(f.target.climb - .004) <= .5 * dt + 1.e-12);
    assert(std::abs(f.target.acceleration - .005) <= .6 * dt + 1.e-12);
    assert(f.report.rejoining == (OT_VERTICAL_AXIS | OT_SPEED_AXIS));
    for (unsigned tick = 0; tick < 8; ++tick) {
        const auto previous = f.target;
        f.update();
        assert(std::abs(f.target.climb - previous.climb) <= .5 * dt + 1.e-12);
        assert(std::abs(f.target.acceleration - previous.acceleration) <= .6 * dt + 1.e-12);
        // A brake command with another selected axis reads every stored axis.
        assert(f.state.height_m == f.target.altitude && f.state.climb_mps == f.target.climb);
        assert(f.state.speed_mps == f.target.speed &&
               f.state.acceleration_mps2 == f.target.acceleration);
    }
    assert(!f.report.rejoining && f.report.selected == OT_LATERAL);

    Fixture lateral;
    lateral.state = {.axes = OT_LATERAL, .course_rad = .00004};
    lateral.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 60.};
    lateral.update();
    assert(!lateral.report.rejoining && lateral.report.selected == OT_SPEED_AXIS);
    assert(lateral.state.course_rad == lateral.report.course_rad);
}

void vertical_braking_room()
{
    for (const double direction : {-1., 1.}) {
        Fixture f;
        const double limit = direction > 0. ? 80. : 2.;
        f.input.selection = {.vertical = OT_ALTITUDE_SELECT, .height_m = limit};
        f.state = {
            .axes = OT_VERTICAL_AXIS, .height_m = limit - .999 * direction, .climb_mps = direction};
        f.target = f.plan;
        f.target.request.frame = 1;
        assert(!ot_select_modes(&f.state, &f.input, &f.target, &f.report));
        assert(f.state.frame == 0 && f.target.altitude == f.plan.altitude);
        f.state.height_m = limit - direction;
        f.update();
        assert(std::abs(f.target.climb - direction * .9975) < 1.e-12);
        const double room = direction * (limit - f.target.altitude);
        assert(std::abs(room - f.target.climb * f.target.climb) < 1.e-10);
    }
}

void moving_handoff()
{
    for (const double direction : {-1., 1.}) {
        Fixture f;
        f.state = {.axes = OT_VERTICAL_AXIS, .height_m = 20., .climb_mps = direction * .995};
        f.plan.climb = direction;
        f.plan.altitude += f.plan.climb * dt;
        f.update();
        // Rejoin a moving reference by matching its rate. Treating the
        // current height as a stationary target would brake away from it.
        assert(std::abs(f.target.climb - direction * .9975) < 1.e-12);
        assert(f.report.rejoining == OT_VERTICAL_AXIS);
        for (unsigned tick = 0; tick < 12; ++tick) {
            const auto previous = f.target;
            f.plan.altitude += f.plan.climb * dt;
            f.update();
            assert(std::abs(f.target.climb - previous.climb) <= .5 * dt + 1.e-12);
            const double expected = previous.altitude + .5 * dt * (previous.climb + f.target.climb);
            assert(std::abs(f.target.altitude - expected) <= .5 * dt * dt + 1.e-12);
        }
        assert(!f.report.rejoining && f.target.altitude == f.plan.altitude);
        assert(f.target.climb == f.plan.climb);
    }
}

void wrapping()
{
    Fixture f;
    f.plan.request.path.course = pi - .005;
    f.input.ground.vn = -60.;
    f.input.ground.ve = 0.;
    f.plan.request.frame = UINT32_MAX - 1;
    f.input.selection = {.lateral = OT_TRACK_SELECT, .angle_rad = -pi + .005};
    f.update();
    assert(f.report.course_rad > pi - .005 && f.report.flags & OT_COURSE_LIMITED);
    for (unsigned tick = 0; tick < 39; ++tick)
        f.update(false);
    assert(f.report.selected == OT_LATERAL);
    f.update(false);
    assert(f.report.selected == OT_LATERAL);
    f.update(false);
    assert(!f.report.selected && (f.report.flags & OT_SELECTION_EXPIRED));
    f.input.selection.issued_frame = f.plan.request.frame + 2u; // future
    f.update(false);
    assert(f.report.flags & OT_SELECTION_EXPIRED);
}

void airspeed_restrictions()
{
    Fixture low;
    low.input.min_tas_mps = 54.;
    low.input.ground.wind_n = 4.;
    low.input.selection = {.vertical = OT_ALTITUDE_SELECT,
                           .speed_mode = OT_GROUND_SPEED,
                           .height_m = 28.,
                           .speed_mps = 55.};
    low.update();
    assert(low.report.flags == OT_SELECTION_LOW_AIRSPEED && low.report.selected == 0);
    assert(low.target.altitude == 20. && low.target.climb == 0. && low.target.speed == 60.);
    low.input.selection.speed_mps = 58.;
    low.update();
    assert(low.report.selected == (OT_SPEED_AXIS | OT_VERTICAL_AXIS));

    Fixture high;
    high.input.ground.wind_n = -10.;
    high.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 68.};
    high.update();
    assert(high.report.flags == OT_SELECTION_HIGH_AIRSPEED && high.target.speed == 60.);
    high.input.selection.speed_mps = 67.;
    high.update();
    assert(high.report.selected == OT_SPEED_AXIS);

    // Destination is feasible. The current track would require 78 m/s
    // while the speed target still has to decelerate from 60 m/s.
    Fixture turning;
    turning.input.ground.wind_n = -18.;
    turning.input.selection = {.lateral = OT_TRACK_SELECT, .angle_rad = pi / 2.};
    turning.update();
    assert(turning.report.flags == OT_SELECTION_HIGH_AIRSPEED && !turning.report.selected);
    assert(turning.target.request.path.kind == OT_LINE);
}

void release_airspeed_reserve()
{
    // Releasing ±0.6 m/s² at 0.6 m/s³ takes one second and 0.3 m/s.
    // The goal and next sample both fit, the release extremum does not.
    for (const double sign : {-1., 1.}) {
        Fixture f;
        f.input.min_tas_mps = 54.;
        f.input.ground.wind_n = sign < 0. ? 5.8 : -16.8;
        f.state = {.axes = OT_SPEED_AXIS, .speed_mps = 60., .acceleration_mps2 = sign * .6};
        f.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 60. - sign};
        f.update();
        assert(!f.report.selected && f.report.rejoining == OT_SPEED_AXIS);
        const unsigned reason = sign < 0. ? OT_SELECTION_LOW_AIRSPEED : OT_SELECTION_HIGH_AIRSPEED;
        assert(f.report.flags & reason);
        assert(f.report.flags & OT_SELECTION_RELEASE_LIMIT);
        assert(std::abs(f.target.acceleration - sign * .597) < 1.e-12);
        assert(std::abs(f.target.speed - (60. + sign * .5985 * dt)) < 1.e-12);
        // Exactly 0.3 m/s available. Releasing towards the opposite
        // target is admissible. Equality must not chatter at the bound.
        f.input.ground.wind_n += sign * .1;
        f.update();
        assert(f.report.selected == OT_SPEED_AXIS);
        assert(!(f.report.flags & OT_SELECTION_RELEASE_LIMIT));
        assert(std::abs(f.target.acceleration - sign * .594) < 1.e-12);
    }
}

void arc_rejoin_without_speed_authority()
{
    for (const double direction : {-1., 1.}) {
        Fixture f;
        f.plan.request.path = {.kind = OT_ORBIT, .east = 3000., .radius = 3000.};
        f.state = {.axes = 7u,
                   .course_rad = .1,
                   .height_m = 20. + direction,
                   .climb_mps = direction,
                   .speed_mps = 60. + direction * 2.,
                   .acceleration_mps2 = direction * .5};
        f.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 64.};
        f.update();
        assert(!f.report.selected && (f.report.flags & OT_SELECTION_INTERRUPTED));
        assert(f.report.rejoining == (OT_SPEED_AXIS | OT_VERTICAL_AXIS));
        assert(f.state.path_lock == OT_GATE_LOCK && f.target.request.path.kind == OT_ORBIT);
        assert(std::abs(f.target.acceleration - direction * .497) < 1.e-12);
        assert(std::abs(f.target.speed - (60. + direction * (2. + dt * .4985))) < 1.e-12);
        assert(std::abs(f.target.climb - direction * .9975) < 1.e-12);
        assert(std::abs(f.target.altitude - (20. + direction * (1. + dt * .99875))) < 1.e-12);
    }
}

void lock_through_arc()
{
    Fixture f;
    f.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 65.};
    f.update();
    assert(f.report.selected == OT_SPEED_AXIS);
    f.input.distance_to_gate = 100.;
    f.update();
    assert(f.state.path_lock == OT_GATE_LOCK);
    f.plan.request.path = {.kind = OT_ORBIT, .east = 3000., .radius = 3000.};
    f.update();
    assert(f.state.path_lock == OT_GATE_LOCK);
    f.input.distance_to_gate = 4000.;
    f.plan.request.path = {.kind = OT_LINE};
    f.update();
    assert(!f.report.selected && (f.report.flags & OT_GATE_APPROACH));
    f.input.selection = {};
    f.update();
    assert(f.state.path_lock == OT_SELECTION_UNLOCKED);
    f.input.selection = {.speed_mode = OT_GROUND_SPEED, .speed_mps = 65.};
    f.update();
    assert(f.report.selected == OT_SPEED_AXIS);
}

void through_controller()
{
    using namespace opentriplex;
    FlightController controller, reviewer;
    FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60., .entry = Entry::Cruise};
    route.waypoints[0].height_m = 20.;
    route.waypoints[1] = {.north_m = 6500., .height_m = 20.};
    Actuators previous{};
    previous.tilt_radians.fill(pi / 2.);
    previous.thrust_newtons.fill(740.);
    previous.surface_radians = {0., 0., .11, .11};
    assert(controller.start({.mass_kg = 2400.}, route, previous, 0, 0) == StartStatus::Ready);
    assert(reviewer.start({.mass_kg = 2400.}, route, previous, 0, 0) == StartStatus::Ready);
    SensorFrame samples{};
    for (auto& lane : samples.lanes) {
        lane.qualified = true;
        lane.navigation.position_m.down = -20.;
        lane.navigation.velocity_mps.north = 60.;
        lane.navigation.attitude = {std::cos(.065), 0., std::sin(.065), 0.};
        lane.air.axial_speed_mps = 60. * std::cos(.13);
        lane.air.density_kg_m3 = 1.225;
        lane.air.wing_support_fraction = .98;
        lane.measured = previous;
    }
    FlightOutput result{};
    auto tick = [&] {
        samples.selection.issued_frame = samples.number;
        for (auto& lane : samples.lanes) {
            lane.frame = samples.number;
            lane.air.time_us = lane.navigation.time_us = lane.readback_time_us = samples.release_us;
        }
        assert(controller.update(samples, result).accepted());
        assert(result.voting_mask == 7u);
        assert(reviewer.confirms_selection(samples, result));
        if (result.selected_axes == 7u) {
            auto forged = result;
            forged.target_ground_speed_mps += .0001;
            assert(!reviewer.confirms_selection(samples, forged));
            forged = result;
            forged.target_acceleration_mps2 += .01;
            assert(!reviewer.confirms_selection(samples, forged));
            auto expired = samples;
            expired.selection.issued_frame -= OT_SELECTION_MAX_AGE + 1u;
            assert(!reviewer.confirms_selection(expired, result));
        }
        FlightOutput checked{};
        assert(reviewer.update(samples, checked).accepted());
        assert(!reviewer.confirms_selection(samples, result));
        ++samples.number;
        samples.release_us += FlightController::period_us;
    };
    samples.selection = {.lateral = LateralMode::Track,
                         .vertical = VerticalMode::Altitude,
                         .speed = SpeedMode::Ground,
                         .angle_rad = .02,
                         .height_m = 21.,
                         .speed_mps = 61.};
    tick();
    assert(!result.selected_axes && result.selection_flags == OT_SELECTION_INHIBITED);
    for (unsigned k = 0; k < 400; ++k)
        tick();
    assert(result.selected_axes == 7 && result.mode == OT_WING);
    assert(result.target_course_rad > 0. && result.target_height_m > 20. &&
           result.target_ground_speed_mps > 60.);
    assert(result.wing.lift_ratio > 1.18 && result.wing.min_true_airspeed_mps > 50.);
    samples.selection.speed_mps = 45.;
    tick();
    assert(result.selected_axes == 0 && result.rejoining_axes == 7);
    assert(result.selection_flags & OT_SELECTION_LOW_AIRSPEED);
    samples.selection.speed_mps = 61.;
    tick();
    assert(result.selected_axes == 7);
    const FlightOutput accepted = result;
    samples.request_return = true;
    tick();
    assert(result.returning && !result.selected_axes && result.route_phase == OT_BRAKE);
    assert(result.selection_flags & OT_SELECTION_INTERRUPTED);
    assert(result.target_height_m == accepted.target_height_m);
    assert(result.target_ground_speed_mps == accepted.target_ground_speed_mps);
    assert(result.target_climb_mps == accepted.target_climb_mps);
    tick();
    assert(result.returning && !result.selected_axes);
}
} // namespace

int main()
{
    admission();
    corridor_overrides_rejoin();
    rejected_tangents();
    rejoin_authority();
    retimed_capture();
    changing_speed_on_slope();
    gate_reentry();
    wind_triangle();
    capture_and_resume();
    bounded_handoff();
    vertical_braking_room();
    moving_handoff();
    wrapping();
    airspeed_restrictions();
    release_airspeed_reserve();
    arc_rejoin_without_speed_authority();
    lock_through_arc();
    through_controller();
}
