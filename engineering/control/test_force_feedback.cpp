// SPDX-License-Identifier: GPL-3.0-or-later
// 前向和垂向独立饱和 / No vehicle integration or artificial clock.
#include "ForceFeedback.hpp"
#include "VectorDirector.hpp"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr double weight = 2400. * F11_G;

ForceObservation horizontal_and_vertical()
{
    ForceObservation m{};
    m.previous_n.fill(1000.);
    m.issued_n.fill(1000.);
    m.measured_tilt_rad = {0., 0., 0., F11_HALF_PI, F11_HALF_PI, F11_HALF_PI};
    return m;
}

void independent_shortfalls()
{
    auto m = horizontal_and_vertical();
    F11ForceTrial trial{.active = 1u,
                        .along_n = 3300.,
                        .up_n = 3000.,
                        .minimum_up_n = 2950.,
                        .proposed = {.1, .2, 1., .02}};
    auto y = force_feedback(trial, m);
    assert(y && y->report.flags == (OT_FORCE_ACTIVE | OT_FORCE_ALONG_MISSED));
    assert(y->report.along.lower_n == 2400. && y->report.along.upper_n == 3600.);
    assert(y->report.up.lower_n == 2950. && y->report.up.upper_n == 3600.);
    assert(y->report.blocked == (OT_BLOCK_SPEED | OT_BLOCK_POWER));
    assert(y->accepted.speed_mps2 == 0. && y->accepted.power_w_kg == 0.);
    assert(y->accepted.height_mps2 == .2 && y->accepted.balance_mps == .02);

    trial.up_n = 3400.;
    trial.along_n = 3000.;
    y = force_feedback(trial, m);
    assert(y && y->report.blocked == OT_BLOCK_HEIGHT);
    assert(y->accepted.height_mps2 == 0. && y->accepted.speed_mps2 == .1);
    assert(y->accepted.power_w_kg == 1. && y->accepted.balance_mps == .02);
    m.pitch_shortfall_nm = 160.;
    y = force_feedback(trial, m);
    assert(y && y->report.blocked == (OT_BLOCK_HEIGHT | OT_BLOCK_BALANCE));

    // Same axial sum, different allocation. A 6,000 N total says
    // nothing about which of the requested components was achieved.
    m.pitch_shortfall_nm = 0.;
    m.issued_n = {1100., 1100., 1100., 900., 900., 900.};
    y = force_feedback(trial, m);
    assert(y && y->report.blocked == (OT_BLOCK_SPEED | OT_BLOCK_POWER));
    assert(y->report.along.residual_n == 300. && y->report.up.residual_n == 100.);

    // At the threshold, the deadband is closed. One more representable
    // step must block only the corresponding direction of accumulation.
    trial.along_n = 2850.;
    y = force_feedback(trial, m);
    assert(y && !y->report.blocked);
    trial.along_n = std::nextafter(trial.along_n, 3000.);
    y = force_feedback(trial, m);
    assert(y && (y->report.blocked & OT_BLOCK_SPEED));
}

void recovery_and_floor()
{
    auto m = horizontal_and_vertical();
    F11ForceTrial trial{.active = 1u,
                        .along_n = 3500.,
                        .up_n = 2600.,
                        .minimum_up_n = 2500.,
                        .retained = {-.2, .4, -.5, -.1},
                        .proposed = {-.1, .3, .3, .1}};
    m.pitch_shortfall_nm = 200.;
    auto y = force_feedback(trial, m);
    assert(y && y->accepted.speed_mps2 == -.1 && y->accepted.height_mps2 == .3);
    assert(y->accepted.power_w_kg == 0. && y->accepted.balance_mps == 0.);
    assert(y->report.blocked == (OT_BLOCK_POWER | OT_BLOCK_BALANCE));
    trial.retained = {};
    trial.proposed = {-.1, .1, -.2, -.1};
    y = force_feedback(trial, m);
    assert(y && !y->report.blocked); // all four corrections oppose their respective shortages

    trial.minimum_up_n = 3200.;
    trial.up_n = trial.along_n = 3000.;
    trial.proposed = {.1, -.1, .2, .1};
    m.pitch_shortfall_nm = 0.;
    y = force_feedback(trial, m);
    assert(y && (y->report.flags & OT_FORCE_FLOOR_MISSED));
    assert(!(y->report.flags & OT_FORCE_FLOOR_IMPOSSIBLE));
    assert(y->report.up.lower_n == 3200. && (y->report.flags & OT_FORCE_UP_OUTSIDE));
    assert(y->report.blocked == (OT_BLOCK_SPEED | OT_BLOCK_HEIGHT | OT_BLOCK_POWER));
    m.limits = ThrustLimits::uniform(1010.);
    y = force_feedback(trial, m);
    assert(y && (y->report.flags & OT_FORCE_FLOOR_IMPOSSIBLE));
    assert(y->report.up.upper_n == 3030. && y->report.along.upper_n == 3030.);
    assert(y->report.up.lower_n == 2400.);
}

void unachievable_and_invalid()
{
    auto m = horizontal_and_vertical();
    F11ForceTrial trial{.active = 1u, .along_n = 0., .up_n = 5000., .minimum_up_n = 1000.};
    m.measured_tilt_rad.fill(F11_HALF_PI);
    auto y = force_feedback(trial, m);
    assert(y && (y->report.flags & OT_FORCE_ALONG_OUTSIDE));
    assert(y->report.up.upper_n == 0. && (y->report.flags & OT_FORCE_UP_OUTSIDE));
    trial.minimum_up_n = 0.;
    trial.up_n = 0.;
    trial.along_n = 6000.;
    trial.proposed.balance_mps = .05;
    y = force_feedback(trial, m);
    assert(y && y->report.flags == OT_FORCE_ACTIVE && y->accepted.balance_mps == .05);

    const auto bad_request = [&](auto edit) {
        auto changed = trial;
        edit(changed);
        assert(!force_feedback(changed, m));
    };
    bad_request([](auto& t) { t.active = 0u; });
    bad_request([](auto& t) { t.retained.speed_mps2 = .751; });
    bad_request([](auto& t) { t.proposed.power_w_kg = 30.01; });
    bad_request([](auto& t) { t.minimum_up_n = -1.; });
    bad_request([](auto& t) { t.along_n = std::numeric_limits<double>::infinity(); });
    bad_request([](auto& t) { t.up_n = std::numeric_limits<double>::quiet_NaN(); });
    m.issued_n[2] += 201.;
    assert(!force_feedback(trial, m));
    m.issued_n[2] = 1050.;
    m.limits = ThrustLimits::uniform(1049.);
    assert(!force_feedback(trial, m));
}

struct Frame {
    F11Pilot pilot{};
    F11PilotInput input{.frame = 8u, .sample_frame = {8u, 8u, 8u}, .valid = 7u};
    F11PilotOutput output{};

    explicit Frame(double floor = .95)
    {
        OtRoute route{.fix = {{0., 0., 12., 0.}, {4500., 0., 12., 0.}},
                      .count = 2u,
                      .entry = OT_FROM_HOVER,
                      .speed = 60.,
                      .min_projected_support = floor};
        for (auto& m : input.lane) {
            m.nav.q[0] = 1.;
            m.nav.p[2] = -12.;
            m.mass = 2400.;
            m.density = 1.225;
            m.winding = .5;
            for (auto& n : m.feedback.thrust)
                n = weight / 6.;
        }
        assert(f11_pilot_init(&pilot, &route, &input.lane[0].feedback, input.frame) == OT_PLAN_OK);
    }
    void accept()
    {
        assert(f11_pilot_step(&pilot, &input, &output) == F11_PILOT_OK);
        assert(output.votes == 7u);
    }
};

void triplex()
{
    Frame mixed;
    mixed.input.lane[0].nav.p[2] += .06;
    mixed.input.lane[2].nav.p[2] -= .06;
    mixed.accept();
    assert(mixed.output.selected == 1u);
    for (unsigned i = 0; i < 3u; ++i) {
        const auto& state = mixed.pilot.lane[i].control;
        const auto& report = mixed.output.feedback.lane[i].force;
        assert(state.force_trial.frame == mixed.input.frame && state.steps == 1u);
        assert(std::abs(report.up.issued_n - weight) < .001);
        assert(std::abs(report.up.residual_n - (1. - i) * 201.6) < .001);
        assert(state.height_i == 0.);
        if (i != 1u) {
            assert(state.force_trial.proposed.height_mps2 != 0.);
            assert(report.blocked == OT_BLOCK_HEIGHT);
        }
        const auto& m = mixed.input.lane[i];
        const auto& issued = mixed.output.action.command;
        const auto valid = [&](const F11Law& control, const OtForceReport& data) {
            return review_force_feedback(control, m, m.feedback, {}, issued, .95, data);
        };
        assert(valid(state, report));
        auto altered = state;
        altered.height_i += .001;
        assert(!valid(altered, report));
        auto forged = report;
        forged.up.issued_n += 1.;
        assert(!valid(state, forged));
        forged = report;
        forged.blocked ^= OT_BLOCK_POWER;
        assert(!valid(state, forged));
    }

    Frame forward;
    for (auto& m : forward.input.lane) {
        m.nav.v[0] = -.2;
        m.nav.p[2] += .05;
    }
    forward.accept();
    const auto& state = forward.pilot.lane[0].control;
    const auto& forces = forward.output.feedback.lane[0].force;
    assert(state.speed_i == 0. && state.height_i > 0.);
    assert(forces.blocked == OT_BLOCK_SPEED);
    assert(forces.along.upper_n == 0. && forces.along.residual_n > 300.);
    assert(std::abs(forward.output.action.residual[0]) < .01);
    assert(std::abs(forces.up.residual_n) < .01);

    Frame scalar(0.);
    for (auto& m : scalar.input.lane)
        m.nav.v[0] = -.2;
    scalar.accept();
    assert(scalar.pilot.lane[0].control.speed_i > 0.);
    for (const auto& row : scalar.output.feedback.lane)
        assert(same_force_report(row.force, {}));
}
} // namespace

int main()
{
    independent_shortfalls();
    recovery_and_floor();
    unachievable_and_invalid();
    triplex();
}
