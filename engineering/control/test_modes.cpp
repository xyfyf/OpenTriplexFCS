// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed input samples only. The director receives no aircraft model.
#include "FlightController.hpp"
#include <cassert>
#include <cmath>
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

void through_controller()
{
    using namespace opentriplex;
    FlightController controller;
    FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60., .entry = Entry::Cruise};
    route.waypoints[0].height_m = 20.;
    route.waypoints[1] = {.north_m = 6500., .height_m = 20.};
    Actuators previous{};
    previous.tilt_radians.fill(pi / 2.);
    previous.thrust_newtons.fill(740.);
    previous.surface_radians = {0., 0., .11, .11};
    assert(controller.start({.mass_kg = 2400.}, route, previous, 0, 0) == StartStatus::Ready);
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
    wind_triangle();
    capture_and_resume();
    wrapping();
    through_controller();
}
