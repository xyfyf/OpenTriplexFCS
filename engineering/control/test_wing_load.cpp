// SPDX-License-Identifier: GPL-3.0-or-later
// Analytic force and energy balances. These samples do not step an aircraft.
#include "wing.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <initializer_list>

namespace
{
constexpr double g = 9.80665;
constexpr double mass = 2400.;
constexpr double density = 1.225;

void close(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-9);
}

OtWingInput input(double speed = 60.)
{
    return {.request = {.frame = 101, .intent = OT_CRUISE, .path = {.kind = OT_LINE}},
            .track = {.vn = speed, .ground_speed = speed, .lateral_budget = 5.},
            .altitude = 12.,
            .airspeed = speed,
            .height_sp = 12.,
            .density = density,
            .mass = mass,
            .support = 1.,
            .tilt_min = 1.55,
            .tilt_max = 1.55,
            .tilt_command = 1.55};
}

OtWing cruise(double speed)
{
    return {.frame = 100,
            .started = 1,
            .mode = OT_WING,
            .stable = 60,
            .blend = 1.,
            .lateral_blend = 1.,
            .heading_blend = 1.,
            .tas = speed};
}

OtWingCommand run(OtWing& state, const OtWingInput& x)
{
    OtWingCommand y{};
    assert(ot_wing_step(&state, &x, &y));
    return y;
}

void turn_energy()
{
    for (double direction : {-1., 1.}) {
        auto x = input();
        x.request.path.kind = OT_TANGENT;
        x.request.path.curvature = direction / 3000.;
        x.track.wind_e = 8.;
        x.climb_sp = 1.;
        x.wind_down = 2.;
        x.climb_accel_sp = .2;
        x.accel_sp = .1;
        auto state = cruise(x.airspeed);
        const auto y = run(state, x);
        const double speed = std::sqrt(60. * 60. + 8. * 8. + 3. * 3.);
        const double power = 60. * .1 - 8. * direction * 1.2 + 3. * .2;
        close(y.tas_sp, speed);
        close(y.load.requested_turn_mps2, direction * 1.2);
        close(y.load.tas_rate_feed_mps2, power / speed);
        // The same eastward wind has opposite effects on left and right turns.
        assert(y.load.tas_rate_feed_mps2 * direction < 0.);
        assert(y.load.tas_floor_mps > 1.06 * y.min_tas);
    }
    auto x = input();
    x.track.wind_n = -20.;
    x.accel_sp = 1.;
    auto state = cruise(x.airspeed);
    auto y = run(state, x);
    assert(y.tas_sp == 77. && y.load.tas_rate_feed_mps2 == 0.);
    x = input();
    x.track.wind_n = 20.;
    x.accel_sp = -1.;
    state = cruise(x.airspeed);
    y = run(state, x);
    assert(y.tas_sp == y.load.tas_floor_mps && y.load.tas_rate_feed_mps2 == 0.);
}

void shared_lift()
{
    // Construct an axial pressure that leaves exactly 0.6 m/s^2 for
    // acceleration after gravity and the model's 8 percent reserve.
    const double available = g + .6;
    const double speed = std::sqrt(available * mass * 1.08 / (.5 * density * 14. * 1.08));
    auto x = input(speed);
    // Use a cross-track recovery on a straight line. This isolates bank
    // authority from the anticipatory speed floor of a planned curve.
    x.track.east = -20.;
    x.track.lateral_budget = 5.; // initial demand reaches the separate yaw-rate limit
    auto state = cruise(speed);
    const auto level = run(state, x);
    close(level.load.available_mps2, available);
    close(level.load.climb_limit_mps2, .6);
    close(level.load.vertical_mps2, g);
    // Full lift permits more bank than the 0.24 rad reference stop.
    assert(std::sqrt(available * available - g * g) > g * std::tan(.24));
    close(level.lateral_limit, g * std::tan(.24));
    close(level.track.bank, .24);
    close(level.track.lateral, level.lateral_limit);
    close(level.track.yaw_rate, level.track.lateral / speed);
    assert(level.flags & OT_BANK_LIMIT);
    x.height_sp += .25;
    state = cruise(speed);
    const auto climbing = run(state, x);
    assert(climbing.lateral_limit < level.lateral_limit && climbing.vertical_accel > 0.);
    close(std::hypot(g + climbing.vertical_accel, climbing.track.lateral), available);
    close(std::tan(climbing.track.bank), climbing.track.lateral / (g + climbing.vertical_accel));
    close(climbing.track.yaw_rate, climbing.track.lateral / speed);
    x.height_sp = 14.;
    x.pitch_deficit = -200.; // opposite sign must not defeat the new limit
    state = cruise(speed);
    const auto capped = run(state, x);
    assert((capped.flags & OT_CLIMB_LIMIT) && (capped.flags & OT_PITCH_LIMIT));
    close(capped.vertical_accel, .6);
    assert(capped.lateral_limit < 1.e-6 && state.balance_i == 0.);
    x.height_sp = 11.;
    x.pitch_deficit = 0.;
    state = cruise(speed);
    const auto descending = run(state, x);
    assert(descending.vertical_accel < 0.);
    close(descending.lateral_limit, level.lateral_limit);
}

void load_prediction()
{
    const auto x = input(56.);
    auto state = cruise(x.airspeed);
    state.accel = -7.;
    state.poor = 19;
    auto y = run(state, x);
    assert(y.reserve > 1.18 && y.load.forecast_reserve < 1.08);
    assert(y.flags & OT_LIFT_FORECAST);
    assert(y.mode == OT_RELOAD && (y.flags & OT_RETURN_LATCH));
    assert(y.load.forecast_axial_mps < x.airspeed && y.lateral_limit == 0.);
    close(y.load.forecast_reserve / y.reserve,
          std::pow(y.load.forecast_axial_mps / x.airspeed, 2.));

    state = cruise(x.airspeed);
    state.accel = 7.;
    y = run(state, x);
    close(y.load.forecast_axial_mps, x.airspeed);
    close(y.load.forecast_reserve, y.reserve);
    assert(!(y.flags & OT_LIFT_FORECAST));

    state = cruise(x.airspeed);
    state.mode = OT_TRANSFER;
    state.stable = 59;
    state.blend = state.heading_blend = state.lateral_blend = .5;
    state.accel = -7.;
    y = run(state, x);
    assert(y.mode == OT_TRANSFER && state.stable == 0 && y.blend <= .5);
    assert(y.tilt_ceiling <= x.tilt_command);

    state = cruise(x.airspeed);
    state.mode = OT_TRANSFER;
    state.stable = 59;
    state.accel = -7.;
    state.frame = 98;
    y = run(state, x);
    assert(y.flags & OT_FRAME_GAP);
    assert(!(y.flags & OT_LIFT_FORECAST) && state.accel == 0. && !state.stable);
}

void allocation_blocks_acquisition()
{
    auto x = input();
    auto state = cruise(x.airspeed);
    state.mode = OT_TRANSFER;
    state.stable = 59;
    state.blend = state.heading_blend = state.lateral_blend = .5;
    x.thrust_deficit = 151.;
    const auto held = run(state, x);
    assert(held.flags & OT_ALLOCATION_LIMIT);
    assert(held.mode == OT_TRANSFER && !state.stable && held.tilt_ceiling <= x.tilt_command);
    x.request.frame++;
    x.thrust_deficit = 0.;
    const auto resuming = run(state, x);
    assert(!(resuming.flags & OT_ALLOCATION_LIMIT) && state.stable == 1);
}

void sustained_power_shortfall()
{
    auto x = input(60.);
    auto state = cruise(60.);
    state.accel = -.8;
    state.energy_guard = {
        .active = 1, .evidence = 29, .deficit_w_kg = 40., .loss_w_kg = 30., .ceiling_mps = 3.5};
    x.track.ground_speed = 63.;
    x.height_sp = 14.;
    x.climb_sp = .5;
    x.climb_accel_sp = .4;
    const auto y = run(state, x);
    assert(y.mode == OT_WING && (y.flags & OT_ENERGY_DEFICIT) && (y.flags & OT_POWER_LIMIT));
    assert(y.thrust_accel == 2.5 && y.energy_guard.limiting && state.balance_i == 0.);
    close(y.climb_demand, y.energy_guard.requested_mps - .01);
    close(y.vertical_accel, std::min(2.05 * y.climb_demand, 2.));
    // Zero demand is not measured recovery. Positive feed-forward
    // cannot bypass a held zero ceiling even when limiting is false.
    state = cruise(60.);
    state.energy_guard = {.active = 1, .held = 1};
    x = input(60.);
    x.climb_accel_sp = .4;
    const auto held = run(state, x);
    assert(!held.energy_guard.limiting && held.energy_guard.history.held);
    close(held.climb_demand, 0.);
    close(held.vertical_accel, 0.);
    ++x.request.frame;
    x.climb_sp = -.5;
    const auto descending = run(state, x);
    assert(descending.climb_demand < 0. && descending.vertical_accel < 0.);
    ++x.request.frame;
    x.request.intent = OT_INBOUND;
    const auto released = run(state, x);
    assert(!released.energy_guard.history.active && !(released.flags & OT_ENERGY_DEFICIT));
}
} // namespace

int main()
{
    turn_energy();
    shared_lift();
    load_prediction();
    allocation_blocks_acquisition();
    sustained_power_shortfall();
}
