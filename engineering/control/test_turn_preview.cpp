// SPDX-License-Identifier: GPL-3.0-or-later
// Closed-form checks at tangent stations and single controller inputs.
#include "wing_internal.h"
#include <cassert>
#include <cmath>
#include <initializer_list>

namespace
{
constexpr double radius = 3000., speed = 60., h = 90.;
void close(double a, double b, double tol = 1.e-11)
{
    assert(std::abs(a - b) <= tol);
}

OtPlan corner(double sign)
{
    const OtRoute route{
        .fix = {{0., 0., 20., 0.}, {4600., 0., 20., radius}, {4600., sign * 5000., 20., 0.}},
        .count = 3,
        .entry = OT_FROM_CRUISE,
        .speed = speed};
    OtPlan plan{};
    assert(ot_plan(&route, &plan) == OT_PLAN_OK && plan.count == 3u);
    return plan;
}

OtTurnPreview at(const OtPlan& plan, unsigned leg, double along)
{
    OtCursor cursor{.leg = leg, .phase = OT_ENROUTE};
    OtTurnPreview result{};
    assert(wing::preview_turn(plan, cursor, along, result));
    assert(result.half_width_m == h);
    return result;
}

void entry_and_exit()
{
    for (const double sign : {-1., 1.}) {
        const auto plan = corner(sign);
        const double line = plan.leg[0].length, arc = plan.leg[1].length;
        const double k = sign / radius;
        close(at(plan, 0, line - h).curvature_per_m, 0.);
        close(at(plan, 0, line).curvature_per_m, .5 * k);
        close(at(plan, 1, 0.).curvature_per_m, .5 * k);
        close(at(plan, 0, line).gradient_per_m2, k / h);
        close(at(plan, 1, 0.).gradient_per_m2, k / h);
        close(at(plan, 1, h).curvature_per_m, k);
        close(at(plan, 1, arc - h).curvature_per_m, k);
        close(at(plan, 1, arc).curvature_per_m, .5 * k);
        close(at(plan, 2, 0.).curvature_per_m, .5 * k);
        close(at(plan, 2, 0.).gradient_per_m2, -k / h);
        close(at(plan, 2, h).curvature_per_m, 0.);
        // The two halves reconstruct a complete curvature step.
        const auto before = at(plan, 0, line - .5 * h);
        const auto after = at(plan, 1, .5 * h);
        close(before.curvature_per_m + after.curvature_per_m, k);
        close(before.gradient_per_m2, .5 * k / h);
        close(after.gradient_per_m2, before.gradient_per_m2);
    }
}

void overlapping_turns()
{
    auto plan = corner(1.);
    // A very short arc contributes only the integrated fraction of its
    // curvature. Symmetric opposite turns cancel at their midpoint.
    plan.leg[1].length = 20.;
    plan.leg[2].length = 30.;
    const auto mid = at(plan, 1, 10.);
    close(mid.gradient_per_m2, 0.);
    close(mid.curvature_per_m, (10. / h + std::sin(wing::pi * 10. / h) / wing::pi) / radius);
    plan.count = 5;
    plan.leg[3] = plan.leg[1];
    plan.leg[3].path.radius = -radius;
    plan.leg[4] = plan.leg[0];
    const auto reverse = at(plan, 2, 15.);
    close(reverse.curvature_per_m, 0.);
    assert(reverse.gradient_per_m2 < 0.);
}

void orbit_seam()
{
    OtRoute route{.fix = {{0., -radius, 20., 0.}, {4200., -radius, 20., 0.}},
                  .count = 2,
                  .entry = OT_FROM_CRUISE,
                  .speed = speed,
                  .loiter_radius = radius};
    OtPlan plan{};
    assert(ot_plan(&route, &plan) == OT_PLAN_OK);
    OtCursor cursor{.frame = 10, .started = 1, .phase = OT_ENROUTE};
    OtPosition reading{.frame = 11, .north = 4200., .east = -radius, .vn = speed, .altitude = 20.};
    OtSetpoint out{};
    assert(ot_follow(&plan, &cursor, &reading, &out));
    assert(out.phase == OT_LOITER && !cursor.established_orbit);
    close(out.request.turn.curvature_per_m, .5 / radius);
    auto move = [&](double angle) {
        ++reading.frame;
        reading.north = 4200. + radius * std::sin(angle);
        reading.east = -radius * std::cos(angle);
        assert(ot_follow(&plan, &cursor, &reading, &out));
    };
    move(-.00001);
    assert(!cursor.established_orbit && out.request.turn.curvature_per_m < .5 / radius);
    move(.04);
    assert(cursor.established_orbit);
    move(-.00001);
    move(0.);
    close(out.request.turn.curvature_per_m, 1. / radius);
    close(out.request.turn.gradient_per_m2, 0.);
    reading.brake = 1;
    move(0.);
    assert(out.phase == OT_BRAKE && !cursor.established_orbit);
    close(out.request.turn.half_width_m, 0.);
}

void control_law()
{
    const auto plan = corner(1.);
    OtCursor cursor{.frame = 7, .started = 1, .phase = OT_ENROUTE};
    OtPosition sample{.frame = 8, .north = plan.leg[0].length, .vn = speed, .altitude = 20.};
    OtSetpoint target{};
    assert(ot_follow(&plan, &cursor, &sample, &target));
    assert(target.leg == 1 && target.request.path.kind == OT_ORBIT);
    OtWingInput input{
        .request = target.request,
        .track = {.north = sample.north, .vn = speed, .ground_speed = speed, .lateral_budget = 1.4},
        .altitude = 20.,
        .airspeed = speed,
        .height_sp = 20.,
        .density = 1.225,
        .mass = 2400.,
        .support = 1.,
        .tilt_min = 1.53,
        .tilt_max = 1.53,
        .tilt_command = 1.53};
    OtWing state{.frame = 7,
                 .started = 1,
                 .mode = OT_WING,
                 .blend = 1.,
                 .lateral_blend = 1.,
                 .heading_blend = 1.,
                 .tas = speed};
    OtWingCommand command{};
    assert(ot_wing_step(&state, &input, &command));
    close(command.track.curvature, 1. / radius);
    close(command.track.turn_curvature, .5 / radius);
    close(command.track.lateral, .6);
    close(command.load.requested_turn_mps2, .6);
    close(command.roll_rate_ff, wing::g * .8 / (wing::g * wing::g + .36));

    // Heading error rotates the desired roll axis into body Y.
    OtAttitudeInput axes{
        .q = {1.}, .yaw = wing::half_pi, .heading_gain = 1., .roll_rate = command.roll_rate_ff};
    OtAttitude attitude{};
    assert(ot_attitude(&axes, &attitude));
    close(attitude.feedforward[0], 0.);
    close(attitude.feedforward[1], command.roll_rate_ff);

    ++input.request.frame;
    input.track.lateral_budget = .5;
    assert(ot_wing_step(&state, &input, &command));
    assert(command.flags & OT_BANK_LIMIT);
    close(command.roll_rate_ff, 0.);
    ++input.request.frame;
    input.request.turn.gradient_per_m2 = NAN;
    assert(!ot_wing_step(&state, &input, &command) && state.frame == 9u);
    input.request.turn = {.curvature_per_m = .001};
    assert(!ot_wing_step(&state, &input, &command) && state.frame == 9u);
}
} // namespace

int main()
{
    entry_and_exit();
    overlapping_turns();
    orbit_seam();
    control_law();
}
