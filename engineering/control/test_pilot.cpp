/* SPDX-License-Identifier: GPL-3.0-or-later
 * Controller-only input fixtures. No vehicle equations or fake timebase. */
#include "pilot11.h"
#include "FinalApproach.hpp"
#include "Departure.hpp"
#include "CorridorProtection.hpp"
#include "ProtectionVote.hpp"
#include "vote11.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static F11Pilot pilot;
static F11PilotInput in;
static F11PilotOutput out;

static OtRoute route(unsigned entry)
{
    OtRoute r = {.count = 2, .entry = entry, .speed = 60.};
    r.fix[0] = OtFix{0., -2000., 12., 0.};
    r.fix[1] = OtFix{4200., -2000., 12., 0.};
    return r;
}

static void start(unsigned entry, uint32_t frame)
{
    OtRoute path = route(entry);
    F11Sense sample = {.density = 1.225, .mass = 2400., .winding = .5};
    sample.nav.q[0] = 1.;
    sample.nav.p[1] = -2000.;
    sample.nav.p[2] = -12.;
    for (unsigned i = 0; i < 6; ++i)
        sample.feedback.thrust[i] = 2400. * F11_G / 6.;
    if (entry == OT_FROM_CRUISE) {
        double theta = .13;
        sample.nav.q[0] = cos(theta * .5);
        sample.nav.q[2] = sin(theta * .5);
        sample.nav.v[0] = path.speed;
        sample.speed = path.speed * cos(theta);
        sample.wing_fraction = .98;
        for (unsigned i = 0; i < 6; ++i) {
            sample.feedback.thrust[i] = 740.;
            sample.feedback.tilt[i] = F11_HALF_PI;
        }
        sample.feedback.surface[2] = sample.feedback.surface[3] = .11;
    }
    in = F11PilotInput{.frame = frame, .valid = 7};
    for (unsigned i = 0; i < 3; ++i) {
        in.lane[i] = sample;
        in.sample_frame[i] = frame;
    }
    assert(f11_pilot_init(&pilot, &path, &sample.feedback, frame) == OT_PLAN_OK);
}

static void accept(void)
{
    const F11Actuators previous = pilot.previous;
    const auto last_yaw = pilot.yaw;
    assert(f11_pilot_step(&pilot, &in, &out) == F11_PILOT_OK);
    assert(out.frame == in.frame && out.selected < 3u && (out.votes & (1u << out.selected)));
    assert(m11_commands_equal(&pilot.previous, &out.action.command));
    assert(pilot.yaw.active && pilot.yaw.frame == out.frame);
    assert(pilot.yaw.yaw_rad == out.action.yaw_ref);
    assert(pilot.yaw.heading_blend == out.action.wing.heading_blend);
    if (last_yaw.active) {
        const double delta = out.action.yaw_ref - last_yaw.yaw_rad;
        assert(fabs(atan2(sin(delta), cos(delta))) <= .11 * F11_DT + 1.e-12);
    }
    F11Flight flight = {out.target.request, previous, out.target.climb_accel, in.thrust_limits};
    assert(f11_publication_ok(&in.lane[out.selected], &flight, &out.action));
    for (unsigned i = 0; i < 6; ++i) {
        assert(fabs(previous.thrust[i] - pilot.previous.thrust[i]) < 200.000000001);
        assert(fabs(previous.tilt[i] - pilot.previous.tilt[i]) < .00170000001);
    }
    for (unsigned j = 0; j < 4; ++j)
        assert(fabs(previous.surface[j] - pilot.previous.surface[j]) < .0140000001);
    ++in.frame;
    for (unsigned i = 0; i < 3; ++i)
        in.sample_frame[i] = in.frame;
}

static void reject(unsigned reason)
{
    F11Pilot saved;
    F11PilotOutput before;
    memcpy(&saved, &pilot, sizeof saved);
    memcpy(&before, &out, sizeof before);
    assert(f11_pilot_step(&pilot, &in, &out) == reason);
    assert(!memcmp(&saved, &pilot, sizeof saved) && !memcmp(&before, &out, sizeof before));
}

static void quarantine(void)
{
    start(OT_FROM_HOVER, UINT32_MAX);
    accept();
    assert(!in.frame && out.votes == 7 && out.target.phase == OT_DEPART);
    ++in.frame;
    reject(F11_PILOT_SEQUENCE);
    --in.frame;
    in.sample_frame[0] = in.sample_frame[1] = UINT32_MAX;
    reject(F11_PILOT_SENSORS);
    in.sample_frame[1] = 0;
    accept();
    assert(out.sensed == 6 && out.votes == 6 && out.quarantine == 1);
    for (unsigned i = 0; i < 19; ++i) {
        accept();
        assert(out.quarantine == 1 && out.votes == 6);
    }
    accept();
    assert(!out.quarantine && out.votes == 7);
    /* A nav divergence is grounds for isolation even at identical thrust. */
    in.lane[2].nav.p[0] += 1.;
    accept();
    assert(out.quarantine == 4 && out.votes == 3 && out.computed == 7);
    in.lane[2].nav.p[0] -= 1.;
    in.valid = 5;
    reject(F11_PILOT_CONSENSUS);
    in.valid = 7;
    for (unsigned i = 0; i < 20; ++i)
        accept();
    assert(!out.quarantine && out.votes == 7);
    in.brake = 1u;
    accept();
    assert(out.brake && out.target.phase == OT_BRAKE);
    in.brake = 0u;
    accept();
    assert(out.brake && out.target.phase >= OT_BRAKE);
}
static void bad_inputs(void)
{
    start(OT_FROM_HOVER, 0);
    OtRoute r = route(OT_FROM_HOVER);
    F11Actuators bad = pilot.previous;
    bad.tilt[1] = 1.;
    F11Pilot original;
    memcpy(&original, &pilot, sizeof pilot);
    assert(f11_pilot_init(&pilot, &r, &bad, 0) == OT_PLAN_INPUT);
    assert(!memcmp(&original, &pilot, sizeof pilot));
    in.lane[0].unavailable = in.lane[1].unavailable = 1;
    reject(F11_PILOT_SENSORS);
    in.lane[0].unavailable = in.lane[1].unavailable = 0;
    in.lane[0].speed = in.lane[1].speed = 30.;
    reject(F11_PILOT_SENSORS);
    in.lane[0].speed = in.lane[1].speed = 0.;
    in.lane[0].nav.p[0] = in.lane[1].nav.p[0] = 100.;
    reject(F11_PILOT_PATH);
    in.lane[0].nav.p[0] = in.lane[1].nav.p[0] = 0.;
    in.lane[0].nav.omega[1] = in.lane[1].nav.omega[1] = NAN;
    reject(F11_PILOT_SENSORS);
    in.lane[0].nav.omega[1] = in.lane[1].nav.omega[1] = 0.;
    accept();
    in.lane[0].nav.p[1] -= 1.;
    in.lane[1].nav.p[1] += 1.;
    reject(F11_PILOT_CONSENSUS);
    in.lane[0].nav.p[1] += 1.;
    in.lane[1].nav.p[1] -= 1.;
    accept();
}

static void wing_and_return(void)
{
    start(OT_FROM_CRUISE, 0);
    for (unsigned i = 0; i < 60; ++i)
        accept();
    assert(out.votes == 7u && out.action.wing.mode == OT_WING);
    assert(out.target.phase == OT_ENROUTE && out.action.wing.blend > 0.);
    for (unsigned i = 0; i < 3; ++i)
        pilot.lane[i].control.steps = UINT32_MAX;
    accept();
    assert(pilot.lane[0].control.steps == UINT32_MAX);
    /* A single low-support channel cannot request a collective return. */
    in.lane[0].wing_fraction = .30;
    accept();
    assert(out.votes == 6 && out.quarantine == 1 && !out.brake);
    in.lane[1].wing_fraction = in.lane[2].wing_fraction = .30;
    accept();
    assert(out.action.wing.mode == OT_RELOAD && out.brake);
    accept();
    assert(out.target.phase == OT_BRAKE && out.target.request.intent == OT_INBOUND);
}

static void circular_reference(void)
{
    start(OT_FROM_CRUISE, 0);
    F11Sense *m = &in.lane[0];
    const double hdg = -2. * F11_HALF_PI + .01;
    const double theta = .13;
    m->nav.q[0] = cos(hdg / 2.) * cos(theta / 2.);
    m->nav.q[1] = -sin(hdg / 2.) * sin(theta / 2.);
    m->nav.q[2] = cos(hdg / 2.) * sin(theta / 2.);
    m->nav.q[3] = sin(hdg / 2.) * cos(theta / 2.);
    m->nav.v[0] = -60.;
    m->nav.p[0] = m->nav.p[1] = 0.;
    F11Flight request = {
        .request = {.intent = OT_CRUISE,
                    .path = {.kind = OT_ORBIT, .north = 0., .east = -3200., .radius = 3200.}},
        .previous = m->feedback};
    F11Target t = {.speed = 60., .altitude = 12.};
    F11Action action;
    F11Law state = {.pitch_ref = theta};
    assert(f11_fly(&state, m, &t, &request, &action));
    assert(action.wing.track.curvature > 0. && action.roll_ref > 0.);
    /* Wrapped yaw error is about -.01 rather than an almost full turn. */
    assert(fabs(state.rate.target[2]) < .06);
    assert(f11_publication_ok(m, &request, &action));
    F11Action damaged = action;
    damaged.slew_mask ^= 1u;
    assert(!f11_publication_ok(m, &request, &damaged));
    damaged = action;
    damaged.command.surface[1] += .025;
    assert(!f11_publication_ok(m, &request, &damaged));
    F11Law saved;
    memcpy(&saved, &state, sizeof state);
    assert(!f11_fly(&state, m, &t, &request, &action));
    assert(!memcmp(&saved, &state, sizeof state));
    assert(!f11_control(&state, m, &t, &action));
    assert(!memcmp(&saved, &state, sizeof state));
}

static void staggered_braking(unsigned valid, int direction)
{
    start(OT_FROM_CRUISE, 0);
    OtRoute path = route(OT_FROM_CRUISE);
    path.fix[1].north = 1620.;
    assert(f11_pilot_init(&pilot, &path, &pilot.previous, 0) == OT_PLAN_OK);
    in.valid = valid;
    for (unsigned k = 0; k <= 54; ++k) {
        double n = 14.54 + .30 * k;
        in.lane[0].nav.p[0] = n + direction * .17;
        in.lane[1].nav.p[0] = n - (valid == 7 ? 0. : direction * .17);
        in.lane[2].nav.p[0] = n - direction * .17;
        accept();
        assert(out.votes == valid && out.quarantine == (7u ^ valid));
        if (k == 51 || k == 52) {
            assert(out.target.phase == (k == 51 ? OT_ENROUTE : OT_BRAKE));
            assert(out.brake == (unsigned)(k == 52));
            if (valid == 7u) {
                assert(out.gate_rule == F11_GATE_PAIR);
                assert(out.realigned == ((k == 51) == (direction > 0) ? 1u : 4u));
            } else
                assert(out.gate_rule == F11_GATE_MIDPOINT && out.realigned == 3u);
        }
    }
}
static void measured_fix_crossing(void)
{
    for (unsigned voters : {3u, 7u})
        for (int direction : {-1, 1}) {
            start(OT_FROM_CRUISE, 0);
            auto path = route(OT_FROM_CRUISE);
            path.count = 3;
            path.fix[2] = path.fix[1];
            path.fix[1].north = 2000.;
            path.approach = opentriplex::example_approach;
            const auto before = pilot.previous;
            assert(f11_pilot_init(&pilot, &path, &before, 0) == OT_PLAN_OK);
            in.valid = voters;
            accept();
            in.lane[0].nav.p[0] = 2000. - direction * .12;
            in.lane[1].nav.p[0] = 2000. + direction * .18;
            in.lane[2].nav.p[0] = 2000. + direction * .15;
            accept();
            const auto& target = out.target;
            const double actual = in.lane[out.selected].nav.p[0];
            assert(out.votes == voters && target.leg == unsigned(direction > 0));
            assert(out.gate_rule == (voters == 3u ? F11_GATE_MIDPOINT : F11_GATE_PAIR));
            assert(target.progress == actual - (direction > 0 ? 2000. : 0.));
            if (direction > 0) {
                assert(target.approach.flags == OT_APPROACH_MONITORING);
                assert(target.approach.remaining_m == 4200. - actual);
            } else
                assert(!target.approach.flags && target.remaining == 2000. - actual);
        }
}

static void invalid_crossing_witness(void)
{
    for (unsigned fault = 0; fault < 5; ++fault) {
        start(OT_FROM_CRUISE, 0);
        OtRoute path = route(OT_FROM_CRUISE);
        path.fix[1].north = 1620.;
        assert(f11_pilot_init(&pilot, &path, &pilot.previous, 0) == OT_PLAN_OK);
        accept();
        in.lane[0].nav.p[0] = 29.82;
        in.lane[1].nav.p[0] = 30.12;
        in.lane[2].nav.p[0] = 30.10;
        auto& bad = in.lane[2];
        if (fault == 0)
            bad.nav.omega[2] = NAN;
        if (fault == 1)
            bad.nav.omega[2] = 2.1;
        if (fault == 2)
            bad.winding = .9;
        if (fault == 3)
            bad.cg[0] = .36;
        // A failure after route sequencing also removes the witness.
        if (fault == 4)
            pilot.lane[2].control.pitch_ref = .5;
        accept();
        assert(out.votes == 3u && out.quarantine == 4u && !out.brake);
        assert(out.target.phase == OT_ENROUTE && out.gate_rule == F11_GATE_MIDPOINT);
    }
}
static void requalify(void)
{
    start(OT_FROM_CRUISE, 0);
    for (unsigned i = 0; i < 65; ++i)
        accept();
    assert(out.action.wing.mode == OT_WING);
    in.valid = 6;
    accept();
    assert(out.quarantine == 1 && out.votes == 6);
    in.valid = 7;
    accept();
    assert(!pilot.lane[0].control.wing.returning && !pilot.lane[0].control.wing.stable);
    assert(pilot.lane[0].control.wing.mode == OT_TRANSFER);
    for (unsigned i = 0; i < 79; ++i) {
        accept();
        assert(out.votes == 6 && out.quarantine == 1 && !out.brake);
    }
    unsigned recovery = 0;
    while (out.quarantine && recovery++ < 500u)
        accept();
    assert(out.votes == 7 && !out.brake && !out.quarantine);
    in.valid = 5;
    accept();
    assert(out.votes == 5 && !out.brake);
}
static void long_absence(void)
{
    start(OT_FROM_HOVER, UINT32_MAX - 110u);
    accept();
    in.valid = 6;
    for (unsigned i = 0; i < 200u; ++i)
        accept();
    in.valid = 7;
    // A bad position, inconsistent peer epochs or a protected lane
    // cannot use a long gap to reset the control history.
    in.lane[0].nav.p[0] = 1.;
    accept();
    assert(out.quarantine == 1u && out.resynchronized == 0u);
    in.lane[0].nav.p[0] = 0.;
    pilot.lane[0].control.wing.protection = OT_HIGH_ALPHA;
    accept();
    assert(out.quarantine == 1u && out.resynchronized == 0u);
    pilot.lane[0].control.wing.protection = 0;
    pilot.lane[2].route.clock++;
    accept();
    assert(out.quarantine == 1u && out.resynchronized == 0u);
    pilot.lane[2].route.clock--;
    accept();
    assert(out.resynchronized == 1u && out.quarantine == 1u && out.votes == 6u);
    assert(out.computed == 7u && pilot.lane[0].route.clock == pilot.lane[1].route.clock);
    for (unsigned i = 0; i < 18u; ++i) {
        accept();
        assert(out.votes == 6u);
    }
    accept();
    assert(!out.quarantine && !out.resynchronized && out.votes == 7u);
}
static void publication_guards(void)
{
    start(OT_FROM_CRUISE, 0);
    F11Sense *m = in.lane;
    F11Flight flight = {
        .request = {.intent = OT_INBOUND, .path = {.kind = OT_LINE, .east = -2000.}},
        .previous = m->feedback};
    F11Target t = {.speed = 60., .altitude = 12.};
    F11Law state = {.pitch_ref = .13};
    F11Action a;
    assert(f11_fly(&state, m, &t, &flight, &a) && a.wing.mode == OT_RELOAD);
    assert(f11_publication_ok(m, &flight, &a));
    F11Action broken = a;
    broken.wing.track.yaw = NAN;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken = a;
    broken.wing.power_measured = INFINITY;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken = a;
    broken.wing.load.vertical_mps2 += .05;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken = a;
    broken.wing.load.forecast_reserve = broken.wing.reserve + .01;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken = a;
    broken.wing.track.flags |= OT_NO_AUTHORITY;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken = a;
    broken.pitch_ref = NAN;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken = a;
    broken.roll_ref = NAN;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken = a;
    broken.wing.mode = OT_ACCELERATE;
    assert(!f11_publication_ok(m, &flight, &broken));
    F11Sense broken_sample = *m;
    memset(broken_sample.nav.q, 0, sizeof broken_sample.nav.q);
    assert(!f11_publication_ok(&broken_sample, &flight, &a));
    flight.request.intent = OT_INHIBIT;
    assert(!f11_publication_ok(m, &flight, &a));
    flight.request.intent = OT_INBOUND;
    F11Action bad = a;
    bad.tilt_ref = F11_HALF_PI - .33 * F11_DT;
    for (unsigned i = 0; i < 6; ++i)
        bad.command.tilt[i] = bad.tilt_ref;
    assert(f11_recheck(m, &bad) && !f11_publication_ok(m, &flight, &bad));
    bad = a;
    bad.wing.tilt_ceiling = 1.;
    assert(!f11_publication_ok(m, &flight, &bad));
    flight.request.intent = OT_CRUISE;
    flight.request.heading_limit = .64;
    flight.request.path.course = .70;
    flight.request.frame++;
    const double previous_yaw = a.yaw_ref;
    assert(f11_fly(&state, m, &t, &flight, &a));
    // The sector clips the destination. The actual attitude reference
    // still moves only one admissible step from the last publication.
    assert(a.yaw_ref == previous_yaw + .11 * F11_DT && (a.wing.flags & OT_WIND_LIMIT));
    assert(a.yaw_rate_rad_s == .11 && state.yaw.yaw_rad == a.yaw_ref);
    assert(state.yaw.active && state.yaw.frame == flight.request.frame);
    broken = a;
    broken.yaw_rate_rad_s = .11001;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken.yaw_rate_rad_s = NAN;
    assert(!f11_publication_ok(m, &flight, &broken));

    // A newly tightened stop takes precedence over the slew allowance.
    flight.request.heading_limit = .0004;
    flight.request.frame++;
    assert(f11_fly(&state, m, &t, &flight, &a));
    assert(a.yaw_ref == flight.request.heading_limit && a.yaw_rate_rad_s == 0.);
    assert(f11_publication_ok(m, &flight, &a));
    broken = a;
    broken.yaw_rate_rad_s = .001;
    assert(!f11_publication_ok(m, &flight, &broken));
    broken.yaw_ref *= -1.;
    broken.yaw_rate_rad_s *= -1.;
    assert(!f11_publication_ok(m, &flight, &broken));

    // In fallback only the rotor command remains. Keep the same
    // one-frame hard stop without inheriting a wing heading history.
    flight.request.frame++;
    flight.request.intent = OT_INHIBIT;
    flight.request.heading_limit = .64;
    flight.request.path.kind = OT_TANGENT;
    flight.request.path.course = .63995;
    flight.request.path.curvature = .0005;
    assert(f11_fly(&state, m, &t, &flight, &a));
    assert(a.wing.mode == OT_FALLBACK && !state.yaw.active);
    assert(fabs(a.yaw_ref - .63995) < 1.e-12 && fabs(a.yaw_rate_rad_s - .01) < 1.e-10);
    broken = a;
    broken.yaw_rate_rad_s = .03;
    assert(!f11_publication_ok(m, &flight, &broken));
}

static void flow_vote()
{
    // Nearly identical attitudes can straddle an active flow boundary.
    // Preserve the two matching protection decisions even when the small
    // position, attitude and command differences fit the ordinary ballot.
    for (unsigned alerted = 1; alerted <= 2; ++alerted) {
        start(OT_FROM_CRUISE, 5u);
        for (unsigned lane = 0; lane < 3; ++lane) {
            const double angle = lane < alerted ? .21801 : .21799;
            auto& sample = in.lane[lane];
            sample.nav.q[0] = cos(angle * .5);
            sample.nav.q[2] = sin(angle * .5);
            sample.speed = 60. * cos(angle);
        }
        accept();
        assert(out.computed == 7u && out.votes == (alerted == 1 ? 6u : 3u));
        assert(out.quarantine == (7u ^ out.votes));
        assert(bool(out.action.wing.flags & OT_FLOW_LIMIT) == (alerted == 2));
    }
}

static void capped_lift_ballot()
{
    start(OT_FROM_HOVER, 0);
    in.thrust_limits.active = 1u;
    for (double& ceiling : in.thrust_limits.upper_n)
        ceiling = 3910.;
    // The single optimistic wing reading cannot erase a rotor support
    // shortfall on two lanes reporting the same actuator command.
    in.lane[0].wing_fraction = .01;
    in.valid = 3u;
    reject(F11_PILOT_CONSENSUS);
    in.valid = 7u;
    accept();
    assert(out.votes == 6u && out.quarantine == 1u && !out.action.wing.rotor.can_support);
    assert(out.action.wing.flags & OT_ROTOR_SHORTFALL);
    assert(out.action.wing.rotor.thrust_bound_n == 23460.);
    in.thrust_limits.upper_n[2] = 3000.;
    reject(F11_PILOT_INPUT);
    in.thrust_limits.active = 0;
    reject(F11_PILOT_INPUT); // never silently discard six nonzero ceilings
}

static void cruise_wind()
{
    start(OT_FROM_CRUISE, 0);
    auto path = route(OT_FROM_CRUISE);
    path.wind_speed_margin_mps = 6.;
    path.approach = opentriplex::example_approach;
    assert(f11_pilot_init(&pilot, &path, &in.lane[0].feedback, 0) == OT_PLAN_OK);
    accept();
    for (unsigned i = 0; i < 3; ++i) {
        auto& wing = pilot.lane[i].control.wing;
        wing = {.frame = 0,
                .started = 1,
                .mode = OT_WING,
                .stable = 60,
                .blend = 1.,
                .lateral_blend = 1.,
                .heading_blend = 1.,
                .tas = 76.};
        in.lane[i].nav.v[0] = 56.;
        in.lane[i].wind[0] = -20.;
        in.lane[i].speed = 76. * cos(.13);
    }
    accept();
    const auto& wind = out.guidance.wind;
    assert(out.votes == 7u && !out.guidance.selected);
    assert(wind.status == OT_WIND_ADJUSTING && wind.goal_mps == 57.);
    assert(out.target.speed < 60. && out.target.speed > 59.99);
    assert(out.action.wing.tas_sp == 77.);
    // Two active lanes still agree when one estimate moves the upper
    // wind bound outside the authorized speed interval.
    in.lane[0].wind[0] = -24.;
    in.lane[0].speed = 80. * cos(.13);
    accept();
    assert(out.votes == 6u && out.quarantine == 1u && out.computed == 7u);
    assert(out.guidance.wind.status == OT_WIND_ADJUSTING);
    const double active = out.target.speed;
    in.brake = 1u;
    accept();
    assert(out.guidance.wind.status == OT_WIND_OFF && out.target.phase == OT_BRAKE);
    assert(out.target.speed == active && out.target.diverted);
}

static void terminal_pair()
{
    start(OT_FROM_HOVER, 0);
    auto r = route(OT_FROM_HOVER);
    r.approach = opentriplex::example_approach;
    assert(f11_pilot_init(&pilot, &r, &in.lane[0].feedback, 0) == OT_PLAN_OK);
    in.valid = 3;
    accept();
    for (unsigned i = 0; i < 2; ++i) {
        pilot.lane[i].route = {.frame = 0,
                               .started = 1,
                               .phase = OT_BRAKE,
                               .height = 12.,
                               .entry_speed = 60.,
                               .approach = {.active = 1}};
        in.lane[i].nav.p[0] = 4199.8;
        in.lane[i].nav.v[0] = i ? 1.26 : 1.24;
        in.lane[i].speed = in.lane[i].nav.v[0];
    }
    accept();
    assert(out.votes == 3 && out.target.phase == OT_BRAKE);
    assert(out.gate_rule == F11_GATE_TERMINAL && out.realigned == 1);
    in.lane[1].nav.v[0] = 1.24;
    accept();
    assert(out.target.phase == OT_HOLD && !out.realigned);
    in.lane[0].nav.p[0] = 4203.01;
    in.lane[1].nav.p[0] = 4202.99;
    accept();
    assert(out.gate_rule == F11_GATE_TERMINAL && out.realigned == 2);
    assert(out.votes == 3 && (out.target.approach.flags & OT_APPROACH_RESTRICTED));
    in.lane[0].nav.p[0] = in.lane[1].nav.p[0] = 4200.;
    accept();
    assert(out.target.approach.flags & OT_APPROACH_RESTRICTED);
}

static void final_gate()
{
    // Two healthy channels straddle the computed gate at identical
    // positions. Only the gate changes. Neither measured speed is copied.
    for (unsigned lanes : {3u, 7u}) {
        start(OT_FROM_CRUISE, 0);
        auto r = route(OT_FROM_CRUISE);
        r.approach = opentriplex::example_approach;
        assert(f11_pilot_init(&pilot, &r, &in.lane[0].feedback, 0) == OT_PLAN_OK);
        in.valid = lanes;
        accept();
        for (unsigned i = 0; i < 3; ++i) {
            in.lane[i].nav.p[0] = 2578.;
            in.lane[i].nav.v[0] = i ? 60.05 : 60.;
        }
        accept();
        assert(out.votes == lanes && out.target.phase == OT_BRAKE);
        assert(out.gate_rule == F11_GATE_TERMINAL && out.realigned == 1);
        assert(pilot.lane[0].route.approach.last_along_mps == 60.);
        assert(pilot.lane[1].route.approach.last_along_mps == 60.05);
    }

    // The selected reference is not allowed to jump to the plan speed
    // if an early, speed-dependent gate overtakes its rejoin.
    start(OT_FROM_CRUISE, 0);
    auto r = route(OT_FROM_CRUISE);
    r.approach = opentriplex::example_approach;
    assert(f11_pilot_init(&pilot, &r, &in.lane[0].feedback, 0) == OT_PLAN_OK);
    accept();
    for (unsigned i = 0; i < 3; ++i) {
        auto& lane = pilot.lane[i];
        lane.director = {.frame = 0,
                         .axes = OT_SPEED_AXIS,
                         .height_m = 12.,
                         .speed_mps = 62.,
                         .acceleration_mps2 = .2};
        in.lane[i].nav.p[0] = 2500.;
        in.lane[i].nav.v[0] = 62.;
        in.lane[i].speed = 62. * cos(.13);
    }
    accept();
    assert(out.target.diverted && !out.target.approach.flags && out.target.phase == OT_BRAKE);
    assert(out.target.speed == 62. && out.target.acceleration == .2);
    assert(out.guidance.flags & OT_SELECTION_INTERRUPTED);
    accept();
    assert(out.target.diverted && out.target.speed > 62.);
}

static void controlled_launch(unsigned valid)
{
    start(OT_FROM_HOVER, 201);
    auto path = route(OT_FROM_HOVER);
    path.launch = opentriplex::example_launch;
    assert(f11_pilot_init(&pilot, &path, &in.lane[0].feedback, in.frame) == OT_PLAN_OK);
    in.valid = valid;
}

static void departure_disagreement()
{
    // A 2 cm split around the height threshold cannot be resolved
    // by averaging positions. Both lanes keep their real height.
    controlled_launch(3u);
    in.lane[0].nav.p[2] = -11.01;
    in.lane[1].nav.p[2] = -10.99;
    accept();
    assert(out.gate_rule == F11_GATE_DEPARTURE && out.realigned == 1u);
    assert(out.votes == 3u && (out.target.launch.flags & OT_LAUNCH_PAUSE));
    assert(out.action.wing.flags & OT_TRANSFER_PAUSED);
    assert(!pilot.lane[0].route.launch.paused && pilot.lane[1].route.launch.paused);
    assert(fabs(out.target.launch.height_loss_m - (out.selected == 0u ? .99 : 1.01)) < 1.e-8);
    for (auto& x : in.lane)
        x.nav.p[2] = -12.;
    // The first command hit the per-station thrust slew limit. Its
    // residual remains evidence on the first good altitude sample.
    accept();
    assert(out.target.launch.flags & OT_LAUNCH_ALLOCATION);
    assert(!pilot.lane[0].route.launch.clear_samples && !pilot.lane[1].route.launch.clear_samples);
    for (unsigned j = 0; j < 39; ++j) {
        accept();
        assert(out.target.launch.flags & OT_LAUNCH_PAUSE);
    }
    accept();
    assert(!(out.target.launch.flags & OT_LAUNCH_PAUSE));
    assert(out.target.acceleration > 0.);

    controlled_launch(7u);
    in.lane[0].nav.p[2] = -10.99;
    in.lane[1].nav.p[2] = in.lane[2].nav.p[2] = -11.01;
    accept();
    assert(out.votes == 6u && out.quarantine == 1u);
    assert(!(out.target.launch.flags & OT_LAUNCH_PAUSE));

    controlled_launch(3u);
    in.lane[0].nav.p[2] = -10.01;
    in.lane[1].nav.p[2] = -9.99;
    accept();
    assert(out.votes == 3u && out.brake && out.target.diverted);
    assert(out.target.phase == OT_HOLD && out.realigned == 1u);
    assert(out.target.launch.flags & OT_LAUNCH_ABORT);
    assert(!(out.action.wing.flags & OT_TRANSFER_PAUSED));
}

static void before_takeover(unsigned valid)
{
    // Construct the prior committed state directly. No integrated
    // position, rotor model or synthetic climb is used in this test.
    start(OT_FROM_CRUISE, 8001u);
    in.valid = valid;
    auto path = route(OT_FROM_HOVER);
    path.launch = opentriplex::example_launch;
    assert(ot_plan(&path, &pilot.plan) == OT_PLAN_OK);
    pilot.launch = {1u, 60., 0.};
    for (unsigned i = 0; i < 3; ++i) {
        auto& lane = pilot.lane[i];
        in.lane[i].nav.p[0] = 1120.;
        lane.route = {.frame = 8000u, .started = 1u, .phase = OT_DEPART, .clock = 8000u};
        lane.route.launch = {.initialized = 1u,
                             .stable_samples = 19u,
                             .speed_mps = 60.,
                             .progress_speed_mps = 60.,
                             .frame = 8000u,
                             .total_frames = 8000u};
        lane.control.pitch_ref = .13;
        lane.control.wing = {.frame = 8000u,
                             .started = 1u,
                             .mode = OT_WING,
                             .stable = 60u,
                             .blend = 1.,
                             .lateral_blend = 1.,
                             .heading_blend = 1.,
                             .tas = 60.};
    }
}

static void current_wing_authority()
{
    // A 100 Hz readback on a 200 Hz controller alternates new and
    // repeated samples. The repeated tick cannot erase a valid dwell.
    for (unsigned held : {7u, 6u}) {
        before_takeover(7u);
        in.reused_feedback = held;
        accept();
        assert(out.target.phase == OT_DEPART && out.target.launch.stable_samples == 19u);
        assert(!(out.target.launch.flags & (OT_LAUNCH_ACQUIRED | OT_LAUNCH_GUARD)));
        assert(out.action.wing.flags & OT_READBACK_HOLD);
        for (const auto& lane : pilot.lane)
            assert(lane.route.launch.stable_samples == 19u && lane.control.steps == 1u);
        in.reused_feedback = 0u;
        accept();
        assert(out.target.phase == OT_ENROUTE && (out.target.launch.flags & OT_LAUNCH_ACQUIRED));
    }

    // A new IMU sample can still invalidate the pending handover.
    before_takeover(7u);
    in.reused_feedback = 7u;
    for (auto& m : in.lane)
        m.nav.omega[0] = 1.;
    accept();
    assert(out.target.phase == OT_DEPART && !out.target.launch.stable_samples);
    assert(out.target.launch.flags & OT_LAUNCH_GUARD);

    // The winner's acceptable torque can miss another lane's demand
    // even if both local solutions are feasible and agree on position.
    before_takeover(3u);
    in.lane[1].nav.omega[0] = .002;
    accept();
    assert(out.target.launch.flags & OT_LAUNCH_ACQUIRED);
    assert(!out.feedback.lane[1].limited);
    before_takeover(3u);
    in.lane[1].nav.omega[0] = .008;
    accept();
    assert(out.votes == 3u && out.target.phase == OT_DEPART);
    assert(out.gate_rule == F11_GATE_DEPARTURE && out.realigned == 3u);
    assert(out.target.launch.flags & OT_LAUNCH_GUARD);
    assert(!(out.target.launch.flags & OT_LAUNCH_ACQUIRED));
    for (unsigned i = 0; i < 2u; ++i) {
        assert(!pilot.lane[i].route.launch.stable_samples);
        assert(pilot.lane[i].control.steps == 1u);
    }
    before_takeover(3u);
    for (auto& lane : pilot.lane)
        lane.route.launch.stable_samples = 18u;
    in.lane[1].nav.omega[0] = .008;
    accept();
    assert(out.selected == 0u && out.target.phase == OT_DEPART);
    assert(pilot.lane[0].route.launch.stable_samples == 19u);
    assert(!pilot.lane[1].route.launch.stable_samples);
    assert(out.feedback.lane[1].limited == 2u);

    before_takeover(3u);
    pilot.lane[1].route.launch.stable_samples = 18;
    accept();
    assert(out.target.phase == OT_DEPART && out.realigned == 1u);
    assert(out.target.launch.stable_samples == 19 && !out.brake);
    accept();
    assert(out.target.phase == OT_ENROUTE && (out.target.launch.flags & OT_LAUNCH_ACQUIRED));
    assert(out.votes == 3u && !pilot.launch.active);

    // 本帧分配否决 / Clean prior residuals do not prove that the fresh
    // roll demand can be delivered within this frame's actuator limits.
    before_takeover(7u);
    for (auto& m : in.lane)
        m.nav.omega[0] = 1.;
    accept();
    assert(out.action.limited && out.target.phase == OT_DEPART);
    assert(!out.target.launch.stable_samples && (out.target.launch.flags & OT_LAUNCH_GUARD));
    assert(!(out.target.launch.flags & OT_LAUNCH_ACQUIRED));

    before_takeover(7u);
    for (auto& lane : in.lane) {
        lane.wind[0] = 20.;
        lane.speed = 40. * cos(.13);
    }
    accept();
    assert(out.action.wing.mode == OT_RELOAD && out.brake);
    assert(out.target.phase == OT_DEPART && !out.target.launch.stable_samples);
    assert(out.target.launch.flags & OT_LAUNCH_GUARD);
    assert(!(out.target.launch.flags & OT_LAUNCH_ACQUIRED));
    assert(out.votes == 7u && out.realigned == 7u);
    accept();
    assert(out.target.phase == OT_BRAKE && out.target.diverted);
    assert(out.target.launch.flags & OT_LAUNCH_REQUESTED);

    // A small lead difference in a non-selected lane must never
    // reappear as a speed step after voter turnover.
    before_takeover(6u);
    pilot.launch = {1u, 59.8, .3};
    for (auto& lane : pilot.lane) {
        lane.route.launch.speed_mps = 59.9;
        lane.route.launch.acceleration_mps2 = .3;
        lane.route.launch.stable_samples = 0;
    }
    accept();
    assert(out.votes == 6u && out.target.speed > 59.8 && out.target.speed < 59.802);
    assert(fabs(out.target.acceleration - .3) <= .00300001);
}

static void displaced_departure()
{
    // 前转复核 / Both cursors initially qualify. Current dynamic pressure
    // invalidates only one release, after all control laws have run.
    for (unsigned isolated = 0; isolated < 3; ++isolated) {
        const unsigned blocked = (isolated + 1u) % 3u;
        const unsigned waiting = (isolated + 2u) % 3u;
        const unsigned voters = 7u ^ (1u << isolated);
        for (unsigned valid : {voters, 7u}) {
            before_takeover(valid);
            in.lane[isolated].nav.p[1] += 1.;
            auto& low = in.lane[blocked];
            // Just below the 1.18 acquisition margin, above the 1.065
            // protection threshold. No rotor-return vote is required.
            low.density = 1.179 * low.mass * F11_G / (.5 * 14. * 1.08 * low.speed * low.speed);
            accept();
            assert(out.computed == valid && out.votes == voters && !out.brake);
            assert(out.quarantine == (1u << isolated));
            assert(out.gate_rule == F11_GATE_DEPARTURE && out.realigned == voters);
            assert(out.target.phase == OT_DEPART &&
                   !(out.target.launch.flags & OT_LAUNCH_ACQUIRED));
            assert(pilot.lane[blocked].route.launch.stable_samples == 0u);
            assert(pilot.lane[waiting].route.launch.stable_samples == 19u);
        }
    }
}

static void displaced_protection()
{
    // 同一保护标志、不同爬升上限 / A navigation outlier cannot erase the
    // tighter ceiling, even when the healthy pair has matching guard bits.
    for (unsigned isolated = 0u; isolated < 3u; ++isolated) {
        const unsigned voters = 7u ^ (1u << isolated);
        const unsigned strict = (isolated + 2u) % 3u;
        const unsigned other = (isolated + 1u) % 3u;
        for (bool both : {false, true}) {
            before_takeover(7u);
            accept();
            in.lane[isolated].nav.p[1] += 1.;
            for (auto& m : in.lane)
                m.nav.p[2] += .15;
            pilot.lane[strict].control.wing.energy_guard = {
                .active = 1, .held = 1, .ceiling_mps = .01};
            if (both)
                pilot.lane[other].control.wing.energy_guard = {
                    .active = 1, .held = 1, .ceiling_mps = .05};
            accept();
            assert(out.computed == 7u && out.votes == voters && out.selected == strict);
            assert(out.quarantine == (1u << isolated));
            assert(out.action.wing.flags & OT_ENERGY_DEFICIT);
            assert(out.action.wing.energy_guard.limiting && out.action.wing.climb_demand <= .01);
        }
    }
    // Two overlapping pairs do not identify a unique outlier. The
    // unprotected majority keeps its own independently computed command.
    before_takeover(7u);
    accept();
    in.lane[0].nav.p[1] -= .24;
    in.lane[2].nav.p[1] += .24;
    pilot.lane[0].control.wing.energy_guard = {.active = 1, .held = 1, .ceiling_mps = .01};
    accept();
    assert(out.votes == 6u && out.quarantine == 1u);
    assert(!(out.action.wing.flags & OT_ENERGY_DEFICIT));
}

static void displaced_reentry()
{
    // 重获前最后一帧 / A new geometry split must reset the nineteenth
    // matching sample. The shadow lane cannot replace a failed voter.
    before_takeover(7u);
    accept();
    pilot.quarantine = 4u;
    pilot.last_votes = 3u;
    pilot.lane[2].healthy = 19u;
    in.lane[2].nav.p[1] += 1.;
    accept();
    assert(out.votes == 3u && out.computed == 7u && out.quarantine == 4u);
    assert(pilot.lane[2].healthy == 0u);
    in.lane[2].nav.p[1] -= 1.;
    accept();
    assert(out.votes == 3u && out.quarantine == 4u && pilot.lane[2].healthy == 1u);

    before_takeover(7u);
    in.lane[2].nav.p[1] += 1.;
    in.rotor.evidence = 5u;
    reject(F11_PILOT_CONSENSUS);
    in.rotor.evidence = 0u;
    pilot.lane[1].control.pitch_ref = .5;
    reject(F11_PILOT_CONSENSUS);
}

static void held_ceiling(unsigned lane, double ceiling)
{
    pilot.lane[lane].control.wing.energy_guard = {.active = 1u, .held = 1u, .ceiling_mps = ceiling};
}

static void protected_supporters()
{
    // 三路位置完全一致 / Vary lane order without changing the aircraft.
    // At 0.15 m below target all lanes request about 0.099 m/s of climb.
    // An isolated guard decision must neither veto nor loosen the pair.
    for (unsigned third = 0; third < 3u; ++third) {
        for (unsigned offset : {1u, 2u}) {
            const unsigned strict = (third + offset) % 3u;
            const unsigned other = (third + 3u - offset) % 3u;
            for (bool unanimous : {false, true}) {
                before_takeover(7u);
                accept();
                for (auto& m : in.lane)
                    m.nav.p[2] += .15;
                held_ceiling(strict, .01);
                held_ceiling(other, .05);
                if (unanimous)
                    held_ceiling(third, .03);
                accept();
                const unsigned isolated = unanimous ? 0u : 1u << third;
                assert(out.computed == 7u && out.votes == (7u ^ isolated));
                assert(out.quarantine == isolated && out.selected == strict);
                assert(out.action.wing.energy_guard.limiting);
                assert(out.action.wing.climb_demand == .01);
                assert(out.action.wing.energy_guard.history.ceiling_mps == .01);
            }
        }
    }
}

static void protected_reentry()
{
    // 第 20 次重获 / The final matching sample may change the group.
    // It must not silently restore medoid-only selection.
    before_takeover(7u);
    accept();
    pilot.quarantine = 4u;
    pilot.last_votes = 3u;
    pilot.lane[2].healthy = 19u;
    for (auto& m : in.lane)
        m.nav.p[2] += .15;
    held_ceiling(0, .05);
    held_ceiling(1, .03);
    held_ceiling(2, .01);
    accept();
    assert(out.votes == 7u && !out.quarantine && out.selected == 2u);
    assert(out.action.wing.climb_demand == .01);
}

static void protected_overlap()
{
    // A and C agree only with the middle lane. A hard limit cannot
    // be met by replacing that common witness with either endpoint.
    before_takeover(7u);
    accept();
    for (auto& m : in.lane)
        m.nav.p[2] += .15;
    in.lane[0].nav.p[0] -= .24;
    in.lane[2].nav.p[0] += .24;
    held_ceiling(0, .01);
    held_ceiling(1, .03);
    held_ceiling(2, .05);
    reject(F11_PILOT_CONSENSUS);
    held_ceiling(1, .01);
    accept();
    assert(out.selected == 1u && !out.quarantine && out.votes != 7u);
    assert(out.action.wing.climb_demand == .01);
}

static void crossing_guards(unsigned valid, unsigned climb, unsigned turn, double side)
{
    before_takeover(valid);
    pilot.plan.corridor = {.half_width_m = 5., .response_s = 1.5};
    accept();
    // Both estimates are near the edge and moving back at 0.9 m/s.
    // The additional 8 cm of error demands a stronger inward correction.
    for (unsigned i = 0; i < 3; ++i) {
        in.lane[i].nav.p[2] += .15;
        in.lane[i].nav.p[1] += side * (i == climb ? 4.40 : 4.48);
        in.lane[i].nav.v[1] = -.90 * side;
        held_ceiling(i, i == turn ? .05 : .01);
    }
}

static void joint_protection()
{
    // 保速与航迹边界 / A and B need different axes protected. Only C
    // has a complete solution. Repeat on either side of the flight path.
    for (double side : {-1., 1.})
        for (unsigned joint = 0; joint < 3u; ++joint) {
            const unsigned climb = (joint + 1u) % 3u;
            const unsigned turn = (joint + 2u) % 3u;
            crossing_guards(7u ^ (1u << joint), climb, turn, side);
            reject(F11_PILOT_CONSENSUS);
            crossing_guards(7u, climb, turn, side);
            accept();
            assert(out.selected == joint && out.votes == 7u && !out.quarantine);
            const auto& wing = out.action.wing;
            assert(wing.climb_demand == .01 && wing.energy_guard.limiting);
            assert(wing.corridor.corrected && wing.corridor.error_m * side > 4.47);
            assert(wing.corridor.boundary_side == (side > 0. ? 1 : -1));
            assert(wing.corridor.command_mps2 * side < 0.);

            // Remove the joint solution. The two matching lanes now
            // agree with each other and both reject the third proposal.
            crossing_guards(7u, climb, turn, side);
            in.lane[joint].nav.p[1] = in.lane[climb].nav.p[1];
            accept();
            assert(out.quarantine == (1u << turn) && out.votes == (7u ^ (1u << turn)));
            assert(out.action.wing.climb_demand == .01);
        }
}

static void guard_ballot()
{
    for (unsigned stricter = 0u; stricter < 2u; ++stricter) {
        before_takeover(3u);
        pilot.plan.corridor = opentriplex::example_corridor;
        accept();
        for (unsigned i = 0; i < 2; ++i)
            in.lane[i].nav.p[1] += i == stricter ? 28.01 : 27.99;
        accept();
        assert(out.votes == 3u && out.selected == stricter);
        assert(out.action.wing.flags & OT_CORRIDOR_HELD);
        assert(out.action.wing.corridor.error_m > 28.);
        F11Action broken = out.action;
        F11Flight flight = {.request = out.target.request, .previous = in.lane[stricter].feedback};
        broken.wing.corridor.error_m -= .02;
        assert(!f11_publication_ok(&in.lane[stricter], &flight, &broken));
    }
    using wing::Preference;
    OtWingCommand a{}, b{};
    a.energy_guard = {.history = {.active = 1, .held = 1, .ceiling_mps = 1.},
                      .limiting = 1,
                      .requested_mps = 1.1,
                      .permitted_mps = 1.};
    b.energy_guard = {
        .history = {.active = 1, .ceiling_mps = 3.5}, .requested_mps = 1.1, .permitted_mps = 1.1};
    a.flags = OT_ENERGY_DEFICIT;
    assert(wing::compare_protection(a, b, false) == Preference::Conflict);
    assert(wing::compare_protection(a, b, true) == Preference::First);
    assert(wing::compare_protection(b, a, true) == Preference::Second);
    b.energy_guard.permitted_mps = 1.5;
    assert(wing::compare_protection(a, b, true) == Preference::Conflict);
    b.energy_guard.permitted_mps = 1.1;
    a.corridor.active = b.corridor.active = 1u;
    b.corridor.history.held = 1u;
    b.corridor.corrected = 1;
    b.corridor.boundary_side = 1;
    b.corridor.command_mps2 = b.corridor.boundary_mps2 = -.1;
    // Neither complete offer dominates. Never take climb from one
    // lane and bank from the other.
    assert(wing::compare_protection(a, b, true) == Preference::Conflict);

    // A nominal command already inside the boundary does not need
    // correction. A peer still has to respect that same one-sided limit.
    for (int side : {-1, 1}) {
        OtWingCommand tight{}, loose{};
        tight.corridor.active = loose.corridor.active = 1u;
        tight.corridor.history.held = loose.corridor.history.held = 1u;
        tight.corridor.boundary_side = side;
        tight.corridor.original_mps2 = tight.corridor.command_mps2 = -side * .20;
        tight.corridor.boundary_mps2 = -side * .10;
        loose.corridor.original_mps2 = loose.corridor.command_mps2 = -side * .05;
        loose.corridor.boundary_mps2 = loose.corridor.original_mps2;
        assert(wing::compare_protection(tight, loose, true) == Preference::First);
        assert(wing::compare_protection(loose, tight, true) == Preference::Second);
        tight.corridor.original_mps2 = tight.corridor.command_mps2 = tight.corridor.boundary_mps2;
        assert(wing::compare_protection(tight, loose, true) == Preference::First);
        assert(wing::compare_protection(loose, tight, true) == Preference::Second);
        // Equal nominal and boundary can also mean that no bound applies.
        tight.corridor.boundary_side = 0;
        assert(wing::compare_protection(tight, loose, true) == Preference::Either);
        tight.corridor.boundary_side = 2;
        assert(wing::compare_protection(tight, loose, true) == Preference::Conflict);
    }
}

static void protected_bank_after_blend()
{
    start(OT_FROM_CRUISE, 10);
    auto& sample = in.lane[0];
    sample.nav.p[1] = 28.4;
    F11Flight flight{.request = {.frame = 10,
                                 .intent = OT_CRUISE,
                                 .path = {.kind = OT_TANGENT, .east = 28.4, .course = .05},
                                 .corridor = opentriplex::example_corridor,
                                 .corridor_path = {.kind = OT_LINE}},
                     .previous = sample.feedback};
    const F11Target ref{.speed = 60., .altitude = 12.};
    F11Law law{.pitch_ref = .13};
    law.wing = {.frame = 9,
                .started = 1,
                .mode = OT_WING,
                .stable = 60,
                .blend = 1.,
                .lateral_blend = .90,
                .heading_blend = .90,
                .tas = 60.};
    F11Action action{};
    assert(f11_fly(&law, &sample, &ref, &flight, &action));
    assert(action.wing.corridor.corrected && action.wing.track.lateral < 0.);
    assert(action.roll_ref < 0. && action.roll_ref >= -.30 * F11_DT);
    assert(f11_publication_ok(&sample, &flight, &action));
    auto forged = action;
    forged.wing.energy_guard.requested_mps = -1.5;
    forged.wing.energy_guard.permitted_mps = forged.wing.climb_demand = -1.5;
    assert(!f11_publication_ok(&sample, &flight, &forged));
    flight.request.corridor_path.east += .1;
    assert(!f11_publication_ok(&sample, &flight, &action));
}

static void selected_speed_vote()
{
    // No automatic wind governor. One lane estimates a small tailwind and
    // the other two a headwind. Selected TAS therefore requires opposite
    // speed ramps. Drop the winning lane before the next release.
    for (const double sign : {-1., 1.}) {
        start(OT_FROM_CRUISE, 0u);
        for (unsigned k = 0; k < 400u; ++k)
            accept();
        for (unsigned i = 0; i < 3u; ++i) {
            const double wind = i == 0u ? sign * .1 : -sign * .1;
            in.lane[i].wind[0] = wind;
            in.lane[i].speed = (60. - wind) * cos(.13);
        }
        in.selection = {.issued_frame = in.frame, .speed_mode = OT_TRUE_AIRSPEED, .speed_mps = 60.};
        accept();
        assert(out.votes == 7u && out.selected == 1u && out.guidance.selected == OT_SPEED_AXIS);
        const double speed = out.target.speed;
        const double accel = out.target.acceleration;
        assert(fabs(accel + sign * .003) < 1.e-12);
        in.valid = 5u;
        accept();
        assert(out.selected == 0u && out.guidance.selected == OT_SPEED_AXIS);
        assert(fabs(out.target.acceleration - (accel + sign * .003)) < 1.e-12);
        assert(fabs(out.target.speed - (speed + .5 * F11_DT * (accel + out.target.acceleration))) <
               1.e-12);
    }
}

static void departure_readbacks()
{
    start(OT_FROM_HOVER, 0u);
    for (unsigned k = 0; k < 200u; ++k)
        accept();
    const double before = out.action.command.tilt[0];
    assert(before > 0.);
    // The third navigation estimate falls outside the compatible pair.
    // Its fresh actuator sample must not supplement the one on lane 0.
    in.lane[2].nav.p[1] += 1.;
    in.reused_feedback = 2u;
    accept();
    assert(out.votes == 3u && out.quarantine == 4u);
    assert(out.target.request.await_readback_pair && (out.action.wing.flags & OT_READBACK_HOLD));
    assert(out.action.command.tilt[0] <= before);
    in.lane[2].nav.p[1] -= 1.;
    in.reused_feedback = 1u;
    accept();
    assert(out.votes == 3u && out.carried_readback == 1u && out.selected == 1u);
    const double held = out.action.command.tilt[0];
    assert(held > before);
    in.reused_feedback = 4u;
    accept();
    assert(out.votes == 3u && !out.target.request.await_readback_pair);
    assert(out.action.command.tilt[0] > held);
    in.reused_feedback = 7u;
    in.brake = 1u;
    accept();
    assert(out.brake && !out.target.request.await_readback_pair);
}

static void cancel_carry()
{
    for (unsigned scenario = 0; scenario < 3; ++scenario) {
        start(OT_FROM_CRUISE, 0u);
        in.valid = 3u;
        accept();
        in.reused_feedback = 2u;
        accept();
        assert(pilot.pending_readback == 1u);
        in.reused_feedback = 1u;
        if (scenario == 0u)
            in.lane[0].feedback.thrust[0] += 1.;
        if (scenario == 1u)
            in.brake = 1u;
        if (scenario == 2u)
            in.reused_feedback = 3u;
        accept();
        assert(!out.carried_readback);
        if (scenario == 1u)
            assert(out.brake && !pilot.pending_readback);
        else
            assert(out.action.wing.flags & OT_READBACK_HOLD);
    }
}

static void staggered_departure()
{
    before_takeover(3u);
    for (auto& lane : pilot.lane)
        lane.route.launch.stable_samples = 18u;
    for (unsigned n = 0; n < 4; ++n) {
        in.reused_feedback = n % 2u ? 1u : 2u;
        accept();
        assert(out.votes == 3u);
        if (n < 3u)
            assert(out.target.phase == OT_DEPART);
        if (n == 1u)
            assert(pilot.lane[0].route.launch.stable_samples == 19u);
    }
    assert(out.target.phase == OT_ENROUTE && (out.target.launch.flags & OT_LAUNCH_ACQUIRED));
}

int main(void)
{
    staggered_departure();
    cancel_carry();
    departure_readbacks();
    selected_speed_vote();
    protected_bank_after_blend();
    guard_ballot();
    departure_disagreement();
    current_wing_authority();
    displaced_departure();
    displaced_protection();
    displaced_reentry();
    protected_supporters();
    protected_reentry();
    protected_overlap();
    joint_protection();
    capped_lift_ballot();
    cruise_wind();
    terminal_pair();
    final_gate();
    flow_vote();
    quarantine();
    bad_inputs();
    wing_and_return();
    circular_reference();
    for (int hand = -1; hand <= 1; hand += 2) {
        staggered_braking(7u, hand);
        staggered_braking(3u, hand);
    }
    requalify();
    long_absence();
    invalid_crossing_witness();
    measured_fix_crossing();
    publication_guards();
    puts("PASS controller-only triplex route, isolation, return, publication and wrap");
    return 0;
}
