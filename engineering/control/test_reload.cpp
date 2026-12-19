// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed measurements and explicit boundary states. No vehicle model.
#include "Departure.hpp"
#include "FinalApproach.hpp"
#include "FlightController.hpp"
#include "Reload.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using namespace opentriplex;
namespace
{
constexpr double mass = 2400.;
constexpr unsigned last_sample = rotor_takeover_samples - 1u;
constexpr double hover_thrust = mass * F11_G / 6.;

OtWingInput hover()
{
    return {.request = {.frame = 10u, .intent = OT_VERTICAL, .path = {.kind = OT_LINE}},
            .track = {.lateral_budget = 1.4},
            .altitude = 12.,
            .height_sp = 12.,
            .density = 1.225,
            .mass = mass,
            .rotor = {1u, 1u, 1., 1., 24500., .25}};
}

OtWing braking(unsigned count = 0)
{
    return {.frame = 9u, .started = 1u, .mode = OT_DECELERATE, .vertical = count, .returning = 1u};
}

OtWingCommand advance(OtWing& state, OtWingInput& input)
{
    OtWingCommand result{};
    assert(ot_wing_step(&state, &input, &result));
    assert(valid_reload_report(result.reload));
    ++input.request.frame;
    return result;
}

void measured_support()
{
    auto x = hover();
    auto s = braking(last_sample);
    x.rotor.measured_fraction = x.rotor.combined_fraction = .60;
    auto y = advance(s, x);
    assert(y.mode == OT_DECELERATE && !s.vertical && (y.flags & OT_WAIT_FOR_ROTORS));
    assert((y.flags & OT_RELOAD_LIMITED) && (y.reload.flags & OT_RELOAD_PROJECTED));
    assert(y.rotor.can_support && (y.reload.flags & OT_RELOAD_SUPPORT));

    // One-frame thrust capacity cannot stand in for actual rotor force.
    x.rotor = {};
    y = advance(s, x);
    assert((y.reload.flags & OT_RELOAD_NO_DATA) && reload_blocks_braking(y.reload));
    assert(!s.vertical && s.returning);
    x.rotor = hover().rotor;
    x.track.ve = 1.251;
    assert(!advance(s, x).reload.samples);
    x.track.ve = 0.;
    x.climb = -.81;
    assert(advance(s, x).reload.flags & OT_RELOAD_SINK);
    x.climb = 0.;
    x.pitch_deficit = -151.;
    assert(advance(s, x).reload.flags & OT_RELOAD_RESIDUAL);
    x.pitch_deficit = 0.;
    x.tilt_min = .12;
    x.tilt_max = .180;
    y = advance(s, x);
    assert(y.tilt_ceiling == 0. && y.tilt_rate == maximum_return_tilt_rate);
    assert(y.reload.tilt_lag_rad == .180 && (y.reload.flags & OT_RELOAD_TILT));
    assert(y.flags & OT_TILT_LAG);
    x.tilt_min = x.tilt_max = 0.;
    x.request.intent = OT_INBOUND;
    assert(!advance(s, x).reload.samples);
    x.request.intent = OT_VERTICAL;
    assert(advance(s, x).reload.samples == 1u);
    x.request.repeated_feedback = 1;
    assert(advance(s, x).reload.samples == 1u);
    x.request.repeated_feedback = 0;
    ++x.request.frame;
    assert(advance(s, x).reload.samples == 1u);
}

void publication_boundary()
{
    auto x = hover();
    auto s = braking(last_sample);
    x.request.repeated_feedback = 1;
    auto y = advance(s, x);
    assert(y.mode == OT_DECELERATE && y.reload.samples == last_sample);
    assert((y.reload.flags & OT_RELOAD_REPEAT) && (y.flags & OT_WAIT_FOR_ROTORS));
    x.request.repeated_feedback = 0;
    x.request.defer_release = 1;
    y = advance(s, x);
    assert((y.reload.flags & OT_RELOAD_PEER) && !(y.reload.flags & OT_RELOAD_RELEASE));
    assert(s.vertical == rotor_takeover_samples && s.returning);
    x.request.defer_release = 0;
    y = advance(s, x);
    assert(y.mode == OT_ROTOR && (y.reload.flags & OT_RELOAD_RELEASE));
    assert(!(y.flags & (OT_WAIT_FOR_ROTORS | OT_RETURN_LATCH)) && !s.vertical);
    auto forged = y.reload;
    forged.flags |= OT_RELOAD_REPEAT;
    assert(!valid_reload_report(forged));
    forged = y.reload;
    --forged.samples;
    assert(!valid_reload_report(forged));
    assert(!advance(s, x).reload.flags);

    auto stale = braking(12u);
    x = hover();
    x.request.defer_release = 1;
    OtWingCommand unchanged{.mode = OT_WING};
    assert(!ot_wing_step(&stale, &x, &unchanged));
    assert(stale.vertical == 12u && stale.frame == 9u && unchanged.mode == OT_WING);
}

void forecast_and_authority()
{
    ReloadSample sample{.rotor = {1u, 1u, .05, 1., 25000., 1.4},
                        .mass_kg = mass,
                        .density_kg_m3 = 1.225,
                        .axial_mps = 28.,
                        .horizontal_mps = 28.,
                        .wing_fraction = .95};
    OtReloadReport r{};
    assert(assess_reload(sample, r) && (r.flags & OT_RELOAD_PROJECTED));
    assert(r.combined_fraction == 1. && r.future_axial_mps == 26.2);
    assert(r.required_rotor_fraction > r.rotor_fraction);
    sample.axial_mps = 65.;
    assert(assess_reload(sample, r) && !reload_blocks_braking(r));
    assert(r.usable_wing_fraction == .95);
    sample.mass_kg = std::numeric_limits<double>::quiet_NaN();
    assert(!assess_reload(sample, r) && r.usable_wing_fraction == .95);

    auto x = hover();
    x.request.intent = OT_INBOUND;
    x.track.vn = x.track.ground_speed = x.airspeed = 65.;
    x.support = 1.;
    x.tilt_min = x.tilt_max = x.tilt_command = 1.5;
    x.rotor = {1, 1, 0., 1., 4500., F11_HALF_PI};
    OtWing cruise{.frame = 9u,
                  .started = 1u,
                  .mode = OT_WING,
                  .blend = 1.,
                  .lateral_blend = 1.,
                  .heading_blend = 1.,
                  .tas = 65.};
    auto fault = cruise;
    const auto healthy = advance(cruise, x);
    assert(healthy.mode == OT_RELOAD && healthy.blend == 1. && cruise.measured_reload);
    x.request.frame = 10;
    x.thrust_deficit = 400.;
    const auto guarded = advance(fault, x);
    assert(guarded.mode == OT_RELOAD && guarded.blend < healthy.blend && !fault.measured_reload);
    x.thrust_deficit = 0.;
    x.rotor.measured_fraction = .08;
    x.rotor.combined_fraction = 1.08;
    const auto shared = advance(cruise, x);
    assert(shared.blend < healthy.blend && shared.blend >= healthy.blend - 1.25 * F11_DT);
    x.rotor.measured_fraction = 0.;
    x.rotor.combined_fraction = 1.;
    assert(advance(cruise, x).blend <= shared.blend);
}

struct VotingFrame {
    F11Pilot pilot{};
    F11PilotInput input{.frame = 10, .sample_frame = {10, 10, 10}, .valid = 7u};
    F11PilotOutput out{};

    explicit VotingFrame(bool approach = false)
    {
        OtRoute route{.count = 2,
                      .entry = approach ? OT_FROM_CRUISE : OT_FROM_HOVER,
                      .speed = 60.,
                      .approach = example_approach};
        route.fix[0].height = 12.;
        route.fix[1] = {4200., 0., 12., 0.};
        F11Actuators previous{};
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            previous.thrust[j] = approach ? 740. : hover_thrust;
            previous.tilt[j] = approach ? 1.5 : 0.;
        }
        assert(f11_pilot_init(&pilot, &route, &previous, 10u) == OT_PLAN_OK);
        pilot.brake = 1u;
        for (unsigned i = 0; i < lane_count; ++i) {
            auto& m = input.lane[i];
            m.mass = mass;
            m.density = 1.225;
            m.winding = .5;
            m.nav.p[0] = approach ? 2700. : 4200.;
            m.nav.p[2] = -12.;
            m.nav.q[0] = 1.;
            m.feedback = previous;
            auto& lane = pilot.lane[i];
            lane.route = {.frame = 9,
                          .started = 1u,
                          .phase = OT_BRAKE,
                          .clock = 10,
                          .anchor_n = 4200.,
                          .height = 12.};
            lane.control.wing = braking(last_sample);
            if (approach) {
                lane.route.approach = {
                    .active = 1, .speed_mps = 60., .braking_mps2 = .5, .last_along_mps = 60.};
                lane.control.wing = {
                    .frame = 9u, .started = 1u, .mode = OT_RELOAD, .returning = 1u, .tas = 60.};
                m.nav.v[0] = m.speed = 60.;
                m.wing_fraction = .98;
            }
        }
    }
    void accept()
    {
        assert(f11_pilot_step(&pilot, &input, &out) == F11_PILOT_OK);
        ++input.frame;
        for (auto& frame : input.sample_frame)
            frame = input.frame;
    }
};

void pair_release_and_majority()
{
    VotingFrame settling;
    settling.input.valid = 3u;
    for (auto& lane : settling.pilot.lane)
        lane.control.wing = braking(0u);
    settling.input.lane[1].nav.omega[0] = .004;
    settling.accept();
    assert(settling.out.votes == 3u && settling.out.action.wing.mode == OT_DECELERATE);
    assert(settling.out.action.wing.reload.samples == 1u);
    assert(settling.pilot.lane[0].control.wing.vertical == 1u);
    assert(!settling.pilot.lane[1].control.wing.vertical);
    assert(settling.out.feedback.lane[1].limited == 2u);
    assert(!settling.pilot.lane[1].control.wing.release_deferred);

    VotingFrame conflict;
    conflict.input.valid = 3u;
    conflict.input.lane[1].nav.omega[0] = .004;
    conflict.accept();
    assert(conflict.out.votes == 3u && conflict.out.realigned == 3u);
    assert(conflict.out.action.wing.mode == OT_DECELERATE);
    assert(conflict.out.action.wing.reload.flags & OT_RELOAD_PEER);
    assert(!(conflict.out.action.wing.reload.flags & OT_RELOAD_RELEASE));
    assert(conflict.pilot.lane[0].control.wing.vertical == rotor_takeover_samples);
    assert(!conflict.pilot.lane[1].control.wing.vertical);
    assert(conflict.pilot.lane[0].control.steps == 1u &&
           conflict.pilot.lane[1].control.steps == 1u);

    VotingFrame pair;
    pair.input.valid = 3u;
    pair.pilot.lane[1].control.wing.vertical = last_sample - 1u;
    pair.accept();
    assert(pair.out.votes == 3u && pair.out.realigned == 1u);
    assert(pair.out.gate_rule == F11_GATE_TERMINAL && pair.out.action.wing.mode == OT_DECELERATE);
    assert(pair.pilot.lane[0].control.wing.vertical == rotor_takeover_samples);
    assert(pair.pilot.lane[1].control.wing.vertical == last_sample);
    assert(pair.pilot.lane[0].control.steps == 1 && pair.pilot.lane[1].control.steps == 1);
    pair.accept();
    assert(pair.out.votes == 3u && pair.out.action.wing.mode == OT_ROTOR);
    assert(pair.out.action.wing.reload.flags & OT_RELOAD_RELEASE);

    VotingFrame majority;
    majority.input.reused_feedback = 1u;
    majority.accept();
    assert(majority.out.votes == 6u && majority.out.action.wing.mode == OT_ROTOR);
    assert(majority.out.quarantine == 1u && !majority.out.realigned);

    VotingFrame wait;
    wait.input.reused_feedback = 6u;
    wait.accept();
    assert(wait.out.votes == 6u && wait.out.action.wing.mode == OT_DECELERATE);
    assert(wait.out.action.wing.reload.samples == last_sample);
    wait.input.reused_feedback = 8u;
    assert(f11_pilot_step(&wait.pilot, &wait.input, &wait.out) == F11_PILOT_INPUT);
    wait.input.reused_feedback = 0u;
    const auto yaw = wait.pilot.yaw;
    wait.pilot.yaw = {};
    assert(f11_pilot_step(&wait.pilot, &wait.input, &wait.out) == F11_PILOT_INPUT);
    wait.pilot.yaw = yaw;
    --wait.pilot.yaw.frame;
    assert(f11_pilot_step(&wait.pilot, &wait.input, &wait.out) == F11_PILOT_INPUT);
}

void return_with_support_warning()
{
    for (unsigned low : {0u, 1u}) {
        for (unsigned dwell : {0u, 1u, last_sample}) {
            VotingFrame test;
            test.pilot.plan.min_projected_support = .95;
            test.input.valid = 3u;
            for (unsigned lane = 0; lane < 2; ++lane) {
                test.pilot.lane[lane].control.wing.vertical = dwell;
                for (auto& thrust : test.input.lane[lane].feedback.thrust)
                    thrust = .95 * mass * F11_G / 6. + (lane == low ? -2. : 2.);
            }
            test.accept();
            const auto& wing = test.out.action.wing;
            assert(test.out.selected == low && wing.mode == OT_DECELERATE);
            assert(wing.flags & OT_ROTOR_SHORTFALL);
            assert(wing.reload.flags & OT_RELOAD_COMMAND_LIMIT);
            assert(!(wing.reload.flags & (OT_RELOAD_PAIRED | OT_RELOAD_PEER | OT_RELOAD_RELEASE)));
            assert(!wing.reload.samples && !test.pilot.lane[low].control.wing.vertical);
            assert(test.pilot.lane[1u - low].control.wing.vertical == dwell + 1u);
        }
    }
}

void asynchronous_pair()
{
    // With alternating 100 Hz feedback no frame contains two new words.
    // Each channel still needs all 80 observations from its own bus.
    for (unsigned first : {1u, 2u}) {
        VotingFrame test;
        test.input.valid = 3u;
        test.input.reused_feedback = first;
        test.accept();
        assert(test.out.votes == 3u && test.out.action.wing.mode == OT_DECELERATE);
        assert(test.out.realigned == (3u ^ first));
        test.input.reused_feedback = 3u ^ first;
        test.accept();
        assert(test.out.votes == 3u && test.out.action.wing.mode == OT_ROTOR);
        assert(test.out.realigned == (3u ^ first));
        assert(test.out.action.wing.reload.samples == rotor_takeover_samples);
        assert(bool(test.out.action.wing.reload.flags & OT_RELOAD_PAIRED) ==
               bool(test.input.reused_feedback & (1u << test.out.selected)));
    }

    VotingFrame expired;
    expired.input.valid = 3u;
    expired.input.reused_feedback = 1u;
    expired.accept();
    expired.input.reused_feedback = 3u;
    expired.accept();
    assert(!expired.pilot.lane[1].control.wing.release_deferred);
    expired.input.reused_feedback = 2u;
    expired.accept();
    assert(expired.out.action.wing.mode == OT_DECELERATE);
    assert(expired.pilot.lane[0].control.wing.release_deferred);

    VotingFrame displaced;
    displaced.input.lane[2].nav.p[0] += 1.;
    displaced.pilot.lane[1].control.wing.vertical = last_sample - 1u;
    displaced.accept();
    assert(displaced.out.votes == 3u && displaced.out.realigned == 1u);
    assert(displaced.out.quarantine == 4u && displaced.out.action.wing.mode == OT_DECELERATE);
}

void stop_on_measured_speed()
{
    VotingFrame f;
    f.input.valid = 3u;
    f.input.lane[0].nav.v[0] = 1.24;
    f.input.lane[1].nav.v[0] = 1.26;
    f.accept();
    assert(f.out.target.phase == OT_BRAKE && f.out.target.request.intent == OT_INBOUND);
    assert(f.out.realigned == 1u && f.out.votes == 3u && !f.out.action.wing.reload.samples);
    f.input.lane[1].nav.v[0] = 1.25;
    f.accept();
    assert(f.out.target.phase == OT_HOLD && f.out.action.wing.reload.samples == 1u);
    for (auto& m : f.input.lane)
        m.nav.v[0] = 1.30;
    f.accept();
    assert(f.out.target.phase == OT_HOLD && !f.out.action.wing.reload.samples);
}

void pause_vote()
{
    VotingFrame f(true);
    f.input.valid = 3u;
    f.pilot.lane[1].control.residual[2] = 151.;
    f.accept();
    const auto& report = f.out.target.approach;
    assert(f.out.votes == 3u && f.out.realigned == 1u && (report.flags & OT_APPROACH_PAUSED));
    assert(std::abs(report.braking_mps2 - .498) < 1.e-12);
    assert(bool(report.flags & OT_APPROACH_PEER_PAUSE) == (f.out.selected == 0u));
    assert(f.pilot.lane[0].route.approach.braking_mps2 ==
           f.pilot.lane[1].route.approach.braking_mps2);
    const auto issued = report.reference_speed_mps;
    f.pilot.lane[0].route.approach.speed_mps -= .08;
    f.pilot.lane[1].route.approach.braking_mps2 = .45;
    f.accept();
    assert(f.out.target.speed <= issued && f.out.target.speed >= issued - .50 * F11_DT);

    VotingFrame majority(true);
    majority.pilot.lane[0].control.residual[2] = 151.;
    majority.accept();
    assert(majority.out.votes == 6u && !(majority.out.target.approach.flags & OT_APPROACH_PAUSED));

    VotingFrame displaced(true);
    displaced.input.lane[2].nav.p[0] += 1.;
    displaced.pilot.lane[1].control.residual[2] = 151.;
    displaced.accept();
    assert(displaced.out.votes == 3u && displaced.out.realigned == 1u);
    assert(displaced.out.target.approach.flags & OT_APPROACH_PAUSED);
}

void tangent_pause_vote()
{
    VotingFrame f(true);
    f.input.valid = 3u;
    for (auto& lane : f.pilot.lane) {
        lane.route.approach = {};
        lane.route.clock = 200;
        lane.route.anchor_n = 2600.;
        lane.route.entry_speed = 60.;
        lane.route.diverted = 1u;
        lane.route.tangent = {.active = 1u, .speed_mps = 59.8, .acceleration_mps2 = -.4};
    }
    f.pilot.lane[1].control.residual[2] = 151.;
    f.accept();
    const auto& t = f.out.target.tangent;
    assert(f.out.votes == 3u && f.out.realigned == 1u);
    assert((t.flags & OT_TANGENT_PAUSED) && (t.flags & OT_TANGENT_RESHAPED));
    assert(std::abs(t.acceleration_mps2 + .397) < 1.e-12);
    assert(t.speed_mps < 59.8 && t.speed_mps > 59.797);
    assert(f.out.target.diverted && !f.out.target.approach.flags);
    assert(bool(t.flags & OT_TANGENT_PEER_PAUSE) == (f.out.selected == 0u));
    assert(f.pilot.lane[0].route.tangent.speed_mps == f.pilot.lane[1].route.tangent.speed_mps);
    const double speed = t.speed_mps;
    const double remaining = t.remaining_m;
    f.pilot.lane[0].route.tangent.speed_mps -= .08;
    f.accept();
    assert(f.out.target.tangent.remaining_m == remaining);
    assert(f.out.target.speed <= speed && f.out.target.speed >= speed - .4 * F11_DT);
}

void final_allocation_veto()
{
    VotingFrame test;
    for (auto& m : test.input.lane)
        m.nav.omega[0] = 1.0;
    const auto before = test.pilot.previous;
    test.accept();
    const auto& action = test.out.action;
    assert(action.limited && (action.wing.reload.flags & OT_RELOAD_COMMAND_LIMIT));
    assert(action.wing.mode == OT_DECELERATE && !action.wing.reload.samples);
    assert((action.wing.flags & OT_RETURN_LATCH) &&
           !(action.wing.reload.flags & OT_RELOAD_RELEASE));
    assert(test.pilot.lane[0].control.wing.returning && !test.pilot.lane[0].control.wing.vertical);
    const F11Flight flight{.request = test.out.target.request, .previous = before};
    assert(f11_publication_ok(&test.input.lane[test.out.selected], &flight, &action));
}

void forged_publication()
{
    VotingFrame frame;
    frame.input.reused_feedback = 7u;
    const auto previous = frame.pilot.previous;
    frame.accept();
    const auto& action = frame.out.action;
    const auto& m = frame.input.lane[frame.out.selected];
    F11Flight flight{.request = frame.out.target.request, .previous = previous};
    assert(f11_publication_ok(&m, &flight, &action));
    auto damaged = action;
    damaged.wing.reload.horizontal_mps += .1;
    assert(!f11_publication_ok(&m, &flight, &damaged));
    damaged = action;
    damaged.wing.reload.flags &= ~unsigned(OT_RELOAD_REPEAT);
    assert(!f11_publication_ok(&m, &flight, &damaged));
    damaged = action;
    damaged.wing.tilt_rate = .34;
    assert(!f11_publication_ok(&m, &flight, &damaged));
    damaged = action;
    damaged.wing.tilt_ceiling = .01;
    assert(!f11_publication_ok(&m, &flight, &damaged));
    damaged = action;
    damaged.wing.reload = {};
    assert(!f11_publication_ok(&m, &flight, &damaged));
    damaged = action;
    damaged.wing.flags &= ~unsigned(OT_WAIT_FOR_ROTORS);
    assert(!f11_publication_ok(&m, &flight, &damaged));
}
} // namespace

int main()
{
    measured_support();
    publication_boundary();
    forecast_and_authority();
    pair_release_and_majority();
    return_with_support_warning();
    asynchronous_pair();
    stop_on_measured_speed();
    pause_vote();
    tangent_pause_vote();
    final_allocation_veto();
    forged_publication();
}
