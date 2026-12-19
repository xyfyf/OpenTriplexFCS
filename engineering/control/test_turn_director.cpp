// SPDX-License-Identifier: GPL-3.0-or-later
// A complete triplex frame at a known station. The inputs are physical
// observations, not outputs from a vehicle model.
#include "TurnDirector.hpp"
#include "FlightController.hpp"
#include <cassert>
#include <cmath>

namespace
{
using namespace opentriplex;
constexpr double pitch = .13;
constexpr double side_wind = -14.;
constexpr double cruise = 60.;
constexpr double mass = 2400.;

struct Frame {
    F11Pilot pilot{};
    F11PilotInput sample{.valid = 7u};
    F11PilotOutput output{};
    OtRoute path{
        .fix = {{0., -4000., 12., 0.}, {6200., -4000., 12., 3600.}, {6200., 4800., 12., 0.}},
        .count = 3,
        .entry = OT_FROM_CRUISE,
        .speed = cruise,
        .wind_speed_margin_mps = 8.};

    Frame()
    {
        for (auto& m : sample.lane) {
            m.nav.p[1] = -4000.;
            m.nav.p[2] = -12.;
            m.nav.v[0] = cruise;
            m.density = 1.225;
            m.mass = mass;
            m.winding = .50;
            m.wing_fraction = .98;
            for (unsigned i = 0; i < 6; ++i) {
                m.feedback.tilt[i] = F11_HALF_PI;
                m.feedback.thrust[i] = 740.;
            }
            m.feedback.surface[2] = m.feedback.surface[3] = .11;
            wind(m, side_wind, side_wind);
        }
        assert(f11_pilot_init(&pilot, &path, &sample.lane[0].feedback, 0) == OT_PLAN_OK);
        accept();
        for (auto& lane : pilot.lane) {
            lane.control.wing = {.frame = 0u,
                                 .started = 1u,
                                 .mode = OT_WING,
                                 .stable = 60,
                                 .blend = 1.,
                                 .lateral_blend = 1.,
                                 .heading_blend = 1.,
                                 .tas = std::hypot(74., 14.)};
        }
        for (auto& m : sample.lane)
            m.nav.p[0] = 1950.;
    }

    static void wind(F11Sense& m, double n, double e)
    {
        m.wind[0] = n;
        m.wind[1] = e;
        const double heading = std::atan2(m.nav.v[1] - e, m.nav.v[0] - n);
        const double cy = std::cos(.5 * heading), sy = std::sin(.5 * heading);
        m.nav.q[0] = cy * std::cos(.5 * pitch);
        m.nav.q[1] = -sy * std::sin(.5 * pitch);
        m.nav.q[2] = cy * std::sin(.5 * pitch);
        m.nav.q[3] = sy * std::cos(.5 * pitch);
        m.speed = std::hypot(m.nav.v[0] - n, m.nav.v[1] - e) * std::cos(pitch);
    }

    void accept()
    {
        const auto before = pilot.previous;
        assert(f11_pilot_step(&pilot, &sample, &output) == F11_PILOT_OK);
        const F11Flight flight{output.target.request, before, output.target.climb_accel,
                               sample.thrust_limits};
        assert(f11_publication_ok(&sample.lane[output.selected], &flight, &output.action));
        assert(pilot.last_selected == output.selected);
        ++sample.frame;
        for (auto& index : sample.sample_frame)
            index = sample.frame;
    }
};

void through_triplex()
{
    Frame test;
    const auto baseline = test.pilot.lane[0];
    test.accept();
    const auto& out = test.output;
    assert(out.votes == 7u && out.target.phase == OT_ENROUTE && out.target.leg == 0u);
    const auto& r = out.guidance.turn;
    assert(!turn_blocked(r) && (r.flags & OT_TURN_ADJUSTING));
    assert(std::abs(r.goal_mps - (77. - std::hypot(14., 14.))) < 1.e-10);
    assert(out.target.speed < 60. && out.target.acceleration == -.003);
    assert(out.guidance.wind.status == OT_WIND_OFF);
    const auto& m = test.sample.lane[0];
    const double bank = std::atan2(2. * (m.nav.q[0] * m.nav.q[1] + m.nav.q[2] * m.nav.q[3]),
                                   1. - 2. * (m.nav.q[1] * m.nav.q[1] + m.nav.q[2] * m.nav.q[2]));
    const auto check =
        wing::review_turn(test.pilot.plan, baseline.director, m, baseline.control.wing, 0u, bank);
    assert(check && same_turn_report(r, check->turn));
    auto changed = r;
    changed.required_m -= .1;
    assert(!same_turn_report(changed, check->turn));
    auto shifted = m;
    shifted.nav.p[0] += .2;
    const auto other = wing::review_turn(test.pilot.plan, baseline.director, shifted,
                                         baseline.control.wing, 0u, bank);
    assert(other && !same_turn_report(r, other->turn));

    // A recovering lane's stale ramp may not supply extra jerk on a vote change.
    const auto speed = out.target.speed;
    const unsigned first = out.selected;
    test.sample.valid = 7u ^ (1u << first);
    for (unsigned i = 0; i < 3u; ++i)
        if (i != first) {
            test.pilot.lane[i].director.speed_mps = 64.;
            test.pilot.lane[i].director.acceleration_mps2 = .8;
        }
    test.accept();
    assert(out.selected != first && out.votes == test.sample.valid);
    // This fixture carries a pitch allocation deficit from the previous
    // observation. Suspend the ramp without accepting either stale speed.
    assert(out.action.wing.flags & OT_ALLOCATION_LIMIT);
    assert(out.guidance.turn.flags & OT_TURN_NO_AUTHORITY);
    assert(std::abs(out.target.speed - (speed - .5 * .003 * F11_DT)) < 1.e-12);
    assert(out.target.acceleration == 0.);
    const double before = out.target.speed;
    test.sample.brake = 1u;
    test.accept();
    assert(out.target.phase == OT_BRAKE && out.target.diverted && !out.guidance.turn.flags);
    assert(out.target.speed == before);
}

void late_or_impossible()
{
    Frame late;
    for (auto& m : late.sample.lane)
        m.nav.p[0] = 2510.;
    late.accept();
    assert(late.output.guidance.turn.flags & OT_TURN_ENTRY_SHORT);
    assert(late.output.target.request.wind_blocked &&
           late.output.action.wing.flags & OT_WIND_LIMIT);

    Frame blocked;
    for (auto& m : blocked.sample.lane)
        Frame::wind(m, 0., -24.);
    blocked.accept();
    assert(blocked.output.guidance.turn.flags & OT_TURN_NO_SPEED);
    assert(blocked.output.target.request.wind_blocked && blocked.output.target.speed == cruise);
    assert(blocked.output.action.wing.flags & OT_WIND_LIMIT);
}

void on_arc()
{
    Frame test;
    for (auto& m : test.sample.lane) {
        m.nav.p[0] = test.pilot.plan.leg[0].end_n;
        m.nav.v[0] = 57.;
        Frame::wind(m, side_wind, side_wind);
    }
    for (auto& lane : test.pilot.lane)
        lane.director = {.frame = 0,
                         .axes = OT_SPEED_AXIS,
                         .height_m = 12.,
                         .speed_mps = 57.,
                         .wind_active = 1u};
    test.sample.selection = {.issued_frame = 1u, .speed_mode = OT_GROUND_SPEED, .speed_mps = 65.};
    test.accept();
    const auto& out = test.output;
    assert(out.target.leg == 1u && (out.guidance.turn.flags & OT_TURN_INSIDE));
    assert(!turn_blocked(out.guidance.turn) && out.target.speed == 57.);
    assert(!out.guidance.selected && (out.guidance.flags & OT_SELECTION_INHIBITED));
    assert(out.target.request.path.kind == OT_ORBIT && out.target.request.turn.half_width_m == 90.);
}

void acquire_from_selection()
{
    // The turn takes the speed axis from the last publication. A
    // height change still needs its own finite rejoin after the tangent.
    for (const bool at_tangent : {false, true}) {
        Frame test;
        for (auto& m : test.sample.lane)
            m.nav.p[0] = at_tangent ? test.pilot.plan.leg[0].end_n : 1950.;
        for (auto& lane : test.pilot.lane)
            lane.director = {.frame = 0,
                             .axes = 7u,
                             .course_rad = .1,
                             .height_m = 13.,
                             .climb_mps = .4,
                             .speed_mps = 62.,
                             .acceleration_mps2 = .5};
        test.sample.selection = {
            .issued_frame = 1u, .speed_mode = OT_GROUND_SPEED, .speed_mps = 65.};
        const auto prior = test.pilot.lane[0];
        test.accept();
        const auto& out = test.output;
        const auto& r = out.guidance.turn;
        assert(r.flags & OT_TURN_REJOIN);
        assert(bool(r.flags & OT_TURN_INSIDE) == at_tangent);
        assert(!out.guidance.selected && out.guidance.rejoining == OT_VERTICAL_AXIS);
        assert(out.guidance.flags & OT_SELECTION_INTERRUPTED);
        assert(out.target.request.path.kind == (at_tangent ? OT_ORBIT : OT_LINE));
        assert(std::abs(out.target.speed - (62. + .4985 * F11_DT)) < 1.e-12);
        assert(std::abs(out.target.acceleration - .497) < 1.e-12);
        assert(std::abs(out.target.climb - .3975) < 1.e-12);
        assert(std::abs(out.target.altitude - (13. + .39875 * F11_DT)) < 1.e-12);
        assert(test.pilot.lane[out.selected].director.path_lock == OT_GATE_LOCK);
        const auto rebuilt = wing::review_turn(test.pilot.plan, prior.director, test.sample.lane[0],
                                               prior.control.wing, out.target.leg, 0.);
        assert(rebuilt && same_turn_report(r, rebuilt->turn));
        assert(out.target.altitude == rebuilt->height_m && out.target.climb == rebuilt->climb_mps);
    }
}

void invalid()
{
    Frame test;
    const auto before = test.pilot.previous;
    test.pilot.last_selected = 3u;
    assert(f11_pilot_step(&test.pilot, &test.sample, &test.output) == F11_PILOT_INPUT);
    assert(test.pilot.next == 1u && test.pilot.previous.tilt[0] == before.tilt[0]);
}
} // namespace

int main()
{
    through_triplex();
    late_or_impossible();
    on_arc();
    acquire_from_selection();
    invalid();
}
