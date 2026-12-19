// SPDX-License-Identifier: GPL-3.0-or-later
// Closed-form checkpoints for approach, arc, closely spaced turns and exit.
#include "TurnSchedule.hpp"
#include "TurnWind.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>

namespace
{
using namespace opentriplex;
constexpr double pi = std::numbers::pi;
void near(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-8);
}

OtPlan corner(double side = 1., double exit_length = 5200.)
{
    OtRoute route{.count = 3, .entry = OT_FROM_CRUISE, .speed = 60., .wind_speed_margin_mps = 8.};
    const double east = -4000. * side;
    route.fix[0] = {0., east, 12., 0.};
    route.fix[1] = {6200., east, 12., 3600.};
    route.fix[2] = {6200., east + side * (3600. + exit_length), 12., 0.};
    OtPlan plan{};
    assert(ot_plan(&route, &plan) == OT_PLAN_OK && plan.count == 3u);
    return plan;
}

TurnObservation approach(double side = 1.)
{
    return {.progress_m = 1950.,
            .along_mps = 60.,
            .wind_east_mps = -20. * side,
            .level_tas_floor_mps = 52.,
            .previous_mps = 60.,
            .authorized = true};
}

OtTurnReport compute(const OtPlan& p, const TurnObservation& x)
{
    const auto result = schedule_turns(p, x);
    assert(result);
    assert(same_turn_report(*result, *result));
    return *result;
}

void lead_distance()
{
    for (double side : {-1., 1.}) {
        auto p = corner(side);
        auto x = approach(side);
        const auto r = compute(p, x);
        assert(r.flags == (OT_TURN_ACTIVE | OT_TURN_ADJUSTING));
        assert(r.turns == 1u && r.first_leg == 1u && r.last_leg == 1u);
        near(r.distance_to_entry_m, 650.);
        near(r.goal_mps, 57.);
        near(r.min_ground_mps, 20. / std::tan(.34));
        near(r.max_ground_mps, 77. - 20.);
        // Two 2 s ramps around 0.5 s at 1.2 m/s², plus response
        // and quantization. At 60 m/s roll-in starts 90 m before entry.
        near(r.reference_motion_m, 4.5 * 58.5);
        near(r.measured_motion_m, r.reference_motion_m);
        near(r.required_m, 90. + 60. * 5.02);
        near(r.margin_m, 650. - r.required_m);
        near(r.speed_mps, 60. - .5 * .6 * .005 * .005);
        near(r.acceleration_mps2, -.003);
        near(r.max_lateral_mps2, 57. * 57. / 3600.);
        assert(!turn_blocked(r));
        x.progress_m = p.leg[0].length - r.required_m;
        assert(!turn_blocked(compute(p, x)));
        x.progress_m += .001;
        assert(compute(p, x).flags & OT_TURN_ENTRY_SHORT);
        x.progress_m = 0.;
        assert(!compute(p, x).flags);
        p.wind_speed_margin_mps = 0.;
        assert(!compute(p, approach(side)).flags);
    }
}

void actual_speed_matters()
{
    auto p = corner();
    auto x = approach();
    x.previous_mps = 57.;
    x.progress_m = 2400.;
    auto r = compute(p, x);
    near(r.reference_motion_m, 0.);
    assert(r.flags & OT_TURN_MEASURED);
    assert(r.flags & OT_TURN_ENTRY_SHORT);
    x.along_mps = 57.;
    r = compute(p, x);
    near(r.required_m, 0.);
    assert(!turn_blocked(r));
    x.leg = 1u;
    x.progress_m = 450.;
    x.bearing_rad = x.progress_m / 3600.;
    r = compute(p, x);
    assert((r.flags & OT_TURN_INSIDE) && !turn_blocked(r));
    near(r.speed_mps, 57.);
    x.wind_east_mps = -10.;
    r = compute(p, x);
    near(r.goal_mps, 57.); // no re-acceleration in a bank
    near(r.acceleration_mps2, 0.);
    x.leg = 2u;
    x.bearing_rad = .5 * pi;
    x.progress_m = 0.;
    r = compute(p, x);
    assert((r.flags & OT_TURN_ROLLOUT) && !(r.flags & OT_TURN_INSIDE));
    near(r.goal_mps, 57.);
    x.progress_m = 89.999;
    assert(compute(p, x).flags & OT_TURN_ROLLOUT);
    x.progress_m = 90.;
    assert(!compute(p, x).flags);
}

void constraints()
{
    auto p = corner();
    auto x = approach();
    x.wind_north_mps = x.wind_east_mps = -14.;
    auto r = compute(p, x);
    // Both endpoints permit 60 m/s. The strongest headwind lies at 45°.
    assert(std::hypot(74., 14.) < 77.);
    near(r.goal_mps, 77. - std::hypot(14., 14.));
    x.wind_north_mps = 0.;
    x.wind_east_mps = -24.;
    r = compute(p, x);
    assert(turn_blocked(r) && (r.flags & OT_TURN_NO_SPEED));
    near(r.speed_mps, 60.);
    x = approach();
    x.authorized = false;
    r = compute(p, x);
    assert(r.flags & OT_TURN_NO_AUTHORITY);
    near(r.speed_mps, 60.);
    for (const double a : {-.6, -.0012, .0012, .6}) {
        x.previous_acceleration_mps2 = a;
        const auto paused = compute(p, x);
        const double time = std::min(.005, std::abs(a) / .6);
        const double remaining = a - std::copysign(.6 * time, a);
        near(paused.acceleration_mps2, remaining);
        near(paused.speed_mps, 60. + .5 * (a + remaining) * time);
        assert(paused.flags & OT_TURN_NO_AUTHORITY);
    }
    r = compute(corner(1., 1650.), approach());
    assert(r.flags & OT_TURN_EXIT_SHORT);
    assert(r.exit_required_m > r.exit_room_m && r.speed_mps == 60.);
    x = approach();
    x.previous_mps = 67.9;
    x.previous_acceleration_mps2 = 1.2;
    assert(compute(p, x).flags & OT_TURN_ENVELOPE);
}

void reverse_pair()
{
    // Two opposite 0.4 rad turns with only 50 m between tangents.
    constexpr double change = .4, radius = 3000.;
    const double leg = 2. * radius * std::tan(.5 * change) + 50.;
    const double n = 3000. + leg * std::cos(change), e = leg * std::sin(change);
    OtRoute route{.fix = {{0., 0., 12., 0.},
                          {3000., 0., 12., radius},
                          {n, e, 12., radius},
                          {n + 4400., e, 12., 0.}},
                  .count = 4,
                  .entry = OT_FROM_CRUISE,
                  .speed = 60.,
                  .wind_speed_margin_mps = 10.};
    OtPlan p{};
    assert(ot_plan(&route, &p) == OT_PLAN_OK && p.count == 5u);
    near(p.leg[2].length, 50.);
    auto x = approach();
    x.wind_east_mps = 0.;
    x.progress_m = p.leg[0].length - 1150.;
    const auto r = compute(p, x);
    assert(r.turns == 2 && r.last_leg == 3u && (r.flags & OT_TURN_GROUP));
    assert((r.flags & OT_TURN_REVERSAL) && !turn_blocked(r));
    assert(r.constraints & static_cast<unsigned>(TurnWindLimit::RollRate));
    near(r.goal_mps, std::cbrt(.06 * 9.80665 * radius * 90.));
    near(r.max_roll_rate_rad_s, .12);
    x.leg = 1;
    x.progress_m = 0.;
    x.along_mps = x.previous_mps = r.goal_mps;
    const auto acquired = compute(p, x);
    assert(acquired.flags & OT_TURN_INSIDE);
    assert(!turn_blocked(acquired));
    // On the straight and through the first 40 m of the following arc
    // both signs contribute to the roll preview. Keep the same cap.
    x.leg = 2;
    x.bearing_rad = change;
    x.progress_m = 25.;
    const auto between = compute(p, x);
    assert((between.flags & OT_TURN_ROLLOUT) && (between.flags & OT_TURN_REVERSAL));
    assert(!(between.flags & OT_TURN_INSIDE) && between.turns == 2u);
    near(between.max_ground_mps, r.max_ground_mps);
    near(between.speed_mps, acquired.speed_mps);
    x.leg = 3;
    x.progress_m = 39.99;
    const auto overlap = compute(p, x);
    assert((overlap.flags & OT_TURN_ROLLOUT) && (overlap.flags & OT_TURN_REVERSAL));
    assert(overlap.flags & OT_TURN_INSIDE);
    near(overlap.max_ground_mps, r.max_ground_mps);
    x.progress_m = 40.01;
    const auto single = compute(p, x);
    assert(!(single.flags & (OT_TURN_ROLLOUT | OT_TURN_REVERSAL)));
    assert(single.first_leg == 3u && single.turns == 1u);
    near(single.speed_mps, acquired.speed_mps);
    assert(single.max_ground_mps > r.max_ground_mps);
}

void invalid()
{
    const auto plan = corner();
    auto x = approach();
    x.leg = plan.count;
    assert(!schedule_turns(plan, x));
    x = approach();
    x.previous_mps = 74.999;
    x.previous_acceleration_mps2 = 1.2;
    assert(!schedule_turns(plan, x));
    x.previous_mps = 40.001;
    x.previous_acceleration_mps2 = -1.2;
    assert(!schedule_turns(plan, x));
    x = approach();
    x.bank_rad = std::numeric_limits<double>::quiet_NaN();
    assert(!schedule_turns(plan, x));
    auto p = plan;
    p.count = OT_MAX_LEGS + 1u;
    assert(!schedule_turns(p, approach()));
    p = plan;
    p.leg[1].path.radius = 0.;
    assert(!schedule_turns(p, approach()));
    p = plan;
    p.leg[1].length = 2.1 * pi * 3600.;
    assert(!schedule_turns(p, approach()));
}
} // namespace

int main()
{
    lead_distance();
    actual_speed_matters();
    constraints();
    reverse_pair();
    invalid();
}
