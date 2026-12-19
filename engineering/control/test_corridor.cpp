// SPDX-License-Identifier: GPL-3.0-or-later
// Direct tests of lateral acquisition, supervision and the energy/roll split.
#include "CorridorProtection.hpp"
#include "FlightController.hpp"
#include "TrackCapture.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace
{
using namespace opentriplex;
OtWing wing_flight()
{
    return {.frame = 7u,
            .started = 1u,
            .mode = OT_WING,
            .stable = 60u,
            .blend = 1.,
            .lateral_blend = 1.,
            .heading_blend = 1.,
            .tas = 60.};
}

OtWingInput line()
{
    const OtPath path{.kind = OT_LINE};
    return {.request = {.frame = 8u,
                        .intent = OT_CRUISE,
                        .path = path,
                        .corridor = example_corridor,
                        .corridor_path = path},
            .track = {.vn = 60., .ground_speed = 60., .lateral_budget = 1.4},
            .altitude = 12.,
            .airspeed = 60.,
            .height_sp = 12.,
            .density = 1.225,
            .mass = 2400.,
            .support = 1.,
            .tilt_min = 1.55,
            .tilt_max = 1.55,
            .tilt_command = 1.55};
}

OtWingCommand run(OtWing& state, const OtWingInput& input)
{
    OtWingCommand command{};
    assert(ot_wing_step(&state, &input, &command));
    const auto& c = command.corridor;
    assert(wing::valid_corridor_report(c, command.lateral_limit, command.track.lateral));
    assert(wing::corridor_flags_match(c, command.flags));
    if (c.active) {
        assert(c.command_mps2 == command.track.lateral);
        assert(std::abs(c.command_mps2) <= command.lateral_limit);
        assert(command.track.bank == std::atan2(c.command_mps2, command.load.vertical_mps2));
    }
    return command;
}

void selected_heading()
{
    for (double side : {-1., 1.}) {
        auto x = line();
        x.track.east = side * 31.;
        x.track.ve = side * 3.5;
        x.request.path = {.kind = OT_TANGENT, .east = x.track.east, .course = side * .14};
        auto state = wing_flight();
        const auto first = run(state, x);
        const auto& c = first.corridor;
        assert(c.active && c.history.held && c.corrected && c.history.restricted_samples == 1);
        assert(first.flags & OT_CORRIDOR_RESTRICTED);
        assert(first.flags & OT_CORRIDOR_CORRECTION);
        // The direct heading is centred on this aircraft's position.
        // The corridor remains tied to the original route.
        assert(first.track.error == 0. && c.error_m == x.track.east && c.across_mps == x.track.ve);
        assert(c.original_mps2 * side > 0. && c.command_mps2 == -side * first.lateral_limit);
        assert(first.track.yaw_rate * side < 0. && first.roll_rate_ff == 0.);
        const double projection = 60. / std::hypot(60., 3.5);
        const double establish = std::atan2(1.4, F11_G) / .30;
        const double travel = (1.5 + establish) * 3.5 + 3.5 * 3.5 / (2.8 * projection);
        assert(std::abs(c.margin_m - (4. - travel)) < 1.e-9);
        assert(std::abs(c.roll_m - establish * 3.5) < 1.e-9 && c.reverse_s == 0.);
        auto corrupt = c;
        corrupt.stopping_m -= .1;
        assert(!wing::valid_corridor_report(corrupt, first.lateral_limit, c.command_mps2));
        corrupt = c;
        corrupt.reasons = 0;
        assert(!wing::valid_corridor_report(corrupt, first.lateral_limit, c.command_mps2));
        assert(!wing::corridor_flags_match(c, first.flags ^ OT_CORRIDOR_HELD));

        x.request.path = x.request.corridor_path;
        x.track.ve *= -1.;
        ++x.request.frame;
        const auto returning = run(state, x);
        assert(returning.corridor.history.held && !returning.corridor.history.restricted_samples);
        assert(returning.corridor.original_mps2 == returning.corridor.command_mps2);

        // Recovery needs consecutive clear samples. The first outside
        // observation immediately discards prior dwell credit.
        x.track.ve = x.track.east = 0.;
        for (unsigned n = 1; n < 40; ++n) {
            ++x.request.frame;
            assert(run(state, x).corridor.history.clear_samples == n);
        }
        ++x.request.frame;
        x.track.east = side * 30.;
        assert(!run(state, x).corridor.history.clear_samples && state.corridor.held);
        x.track.east = 0.;
        for (unsigned n = 0; n < 40; ++n) {
            ++x.request.frame;
            run(state, x);
        }
        assert(!state.corridor.held);
    }
}

void arc_geometry()
{
    for (double side : {-1., 1.}) {
        auto x = line();
        const OtPath orbit{.kind = OT_ORBIT, .east = side * 3000., .radius = side * 3000.};
        x.request.corridor_path = x.request.path = orbit;
        x.track.east = -side * 20.;
        x.track.ve = -side * 3.;
        auto state = wing_flight();
        const auto y = run(state, x);
        const auto& c = y.corridor;
        assert(c.history.held && c.reasons);
        assert(std::abs(c.turn_mps2 - side * 3600. / 3020.) < 1.e-9);
        const double projected = 1.4 * 60. / std::hypot(60., 3.);
        assert(std::abs(c.available_mps2 - (projected - 3600. / 3020.)) < 1.e-9);
        assert(y.track.lateral == side * 1.4 && !c.corrected); // LNAV already stronger
        assert(y.flags & OT_BANK_LIMIT);
        // No contribution from a following tangent or a preview window.
        assert(c.curvature_per_m == 1. / orbit.radius && y.roll_rate_ff == 0.);
    }
}

void bank_reversal()
{
    for (double sign : {-1., 1.}) {
        // The aircraft is moving slightly towards the centre, but its
        // bank will reverse that drift before the recovery is established.
        auto x = line();
        x.bank = sign * .15;
        x.track.east = sign * 30.;
        x.track.ve = -sign * .1;
        x.track.wind_e = sign * 8.;
        x.request.path = {.kind = OT_TANGENT, .east = x.track.east, .course = sign * .14};
        auto state = wing_flight();
        const auto cmd = run(state, x);
        const auto& report = cmd.corridor;
        assert(report.edge_sign == sign && report.bank_rad == x.bank);
        assert(report.drift_mps > 0. && report.margin_m < 0. && report.corrected);
        assert(std::abs(report.reverse_s - .5) < 1.e-12);
        assert(report.command_mps2 == -sign * cmd.lateral_limit);
        assert(report.wind_across_mps == sign * 8. && report.wind_along_mps == 0.);
        for (auto field :
             {&OtCorridorReport::bank_rad, &OtCorridorReport::reverse_s,
              &OtCorridorReport::edge_sign, &OtCorridorReport::roll_m,
              &OtCorridorReport::wind_projection, &OtCorridorReport::wind_across_mps}) {
            auto corrupt = report;
            corrupt.*field += .001;
            assert(!wing::valid_corridor_report(corrupt, cmd.lateral_limit, cmd.track.lateral));
        }
    }
}

void centreline_symmetry()
{
    for (double offset : {0., 1.e-8, -1.e-8}) {
        double sum = 0.;
        for (double side : {-1., 1.}) {
            const auto x = line();
            OtCorridorHistory h{.held = 1};
            OtWingCommand y{.mode = OT_WING, .lateral_blend = 1.};
            y.lateral_limit = 1.4;
            y.load.vertical_mps2 = F11_G;
            y.track.along = 60.;
            y.track.error = side * offset;
            y.track.across = side;
            y.track.lateral = side * 1.4;
            assert(wing::protect_corridor(h, x, y));
            assert(y.track.lateral * side < 0.);
            sum += y.track.lateral;
        }
        assert(std::abs(sum) < 1.e-12);
    }

    auto x = line();
    x.track.lateral_budget = 5.;
    x.track.ve = 2.;
    x.track.east = 31.;
    auto state = wing_flight();
    const auto y = run(state, x);
    assert(y.lateral_limit <= y.load.vertical_mps2 * std::tan(.24));
    assert(std::abs(y.track.bank) <= .24 + 1.e-12);
}

void selection_lock()
{
    OtModeInput data{
        .selection = {.issued_frame = 9, .lateral = OT_TRACK_SELECT, .angle_rad = .1},
        .ground = {.east = 26., .vn = 60., .ve = 1.5, .ground_speed = 60., .lateral_budget = 1.4},
        .distance_to_gate = 2200.,
        .established = 1u};
    OtModeState modes{};
    OtModeReport output{};
    OtSetpoint nominal{.request = line().request,
                       .phase = OT_ENROUTE,
                       .altitude = 12.,
                       .speed = 60.,
                       .cross_track = 26.};
    nominal.request.frame = 9;
    // 26 + 1.5*1.5 + 1.5²/2 exceeds the inner 28 m guard.
    assert(ot_select_modes(&modes, &data, &nominal, &output));
    assert(!output.selected && (output.flags & OT_PATH_GUARD));
    data.ground.east = data.ground.ve = nominal.cross_track = 0.;
    ++nominal.request.frame;
    assert(ot_select_modes(&modes, &data, &nominal, &output));
    assert(output.flags & OT_PATH_GUARD);
    auto circle = nominal;
    circle.phase = OT_ENROUTE;
    circle.request.corridor_path =
        circle.request.path = {.kind = OT_ORBIT, .east = 3000., .radius = 3000.};
    ++circle.request.frame;
    assert(ot_select_modes(&modes, &data, &circle, &output));
    assert(modes.path_lock == OT_CORRIDOR_LOCK);
    nominal.request.frame = circle.request.frame;
    data.selection = {};
    ++nominal.request.frame;
    assert(ot_select_modes(&modes, &data, &nominal, &output));
    data.corridor_held = 1;
    data.selection = {.issued_frame = 12, .lateral = OT_TRACK_SELECT, .angle_rad = -.1};
    ++nominal.request.frame;
    assert(ot_select_modes(&modes, &data, &nominal, &output));
    assert(output.flags & OT_PATH_GUARD);
}

void near_zero_drift()
{
    for (double side : {-1., 1.}) {
        double prior = 0.;
        for (double drift : {0., -1.e-9, 1.e-9}) {
            auto x = line();
            x.track.east = side * 28.4;
            x.track.ve = drift;
            x.request.path = {.kind = OT_TANGENT, .east = x.track.east, .course = side * .05};
            auto state = wing_flight();
            const auto y = run(state, x);
            assert(y.corridor.original_mps2 * side > 0.);
            assert(y.corridor.command_mps2 * side < 0.);
            if (drift != 0.)
                assert(std::abs(y.corridor.command_mps2 - prior) < 1.e-9);
            prior = y.corridor.command_mps2;
        }
    }
}

void invalid_reference()
{
    auto x = line();
    auto state = wing_flight();
    auto valid = run(state, x);
    auto saved = valid;
    ++x.request.frame;
    x.request.corridor_path.east = .2; // a displaced mission line hidden behind LNAV
    assert(!ot_wing_step(&state, &x, &saved));
    assert(state.frame == 8 && saved.corridor.margin_m == valid.corridor.margin_m);
    x.request.corridor_path = x.request.path;
    x.request.corridor.response_s = std::numeric_limits<double>::quiet_NaN();
    assert(!ot_wing_step(&state, &x, &saved));
    x.request.corridor = {};
    x.request.corridor_path = {};
    assert(!run(state, x).corridor.active);
    assert(!wing::valid_corridor_limits({0., .5}));
    assert(!wing::valid_corridor_limits({120., .1}));
    assert(!wing::valid_corridor_history({.held = 1u, .clear_samples = 40u}));
    assert(!wing::valid_corridor_history({.restricted_samples = 1u}));
}

void protection_during_climb()
{
    auto x = line();
    x.track.east = 31.;
    x.track.ve = 1.5;
    x.airspeed = 52.8;
    auto state = wing_flight();
    state.tas = x.airspeed;
    const auto level = run(state, x);
    assert(level.lateral_limit > 1.);
    state = wing_flight();
    state.tas = x.airspeed;
    x.height_sp = 15.;
    x.track.ground_speed = x.airspeed;
    x.climb_sp = 2.;
    const auto climbing = run(state, x);
    assert(climbing.lateral_limit < level.lateral_limit);
    assert(climbing.corridor.available_mps2 ==
           climbing.lateral_limit * climbing.corridor.wind_projection);
    assert(climbing.corridor.vertical_mps2 == climbing.load.vertical_mps2);
    assert(climbing.corridor.margin_m < level.corridor.margin_m);
    assert(climbing.flags & OT_CORRIDOR_RESTRICTED);
}
} // namespace

int main()
{
    selected_heading();
    arc_geometry();
    bank_reversal();
    centreline_symmetry();
    selection_lock();
    near_zero_drift();
    invalid_reference();
    protection_during_climb();
}
