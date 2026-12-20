/* SPDX-License-Identifier: GPL-3.0-or-later
 * C API checks using fixed sensor samples, analytic geometry and frame
 * boundaries. No plant, numerical trajectory integration or tuning sweep. */
#include "wing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error "Wing checks require active assertions"
#endif

static const double pi = 3.14159265358979323846, g = 9.80665;
static void near_value(double a, double b)
{
    assert(fabs(a - b) < 1.e-10);
}
static void flags(unsigned got, unsigned required)
{
    assert((got & required) == required);
}

static void reject_track(const OtPath *p, const OtTrackSample *m)
{
    OtTrack out, before;
    memset(&out, 0x5a, sizeof out);
    memcpy(&before, &out, sizeof before);
    assert(!ot_track(p, m, &out));
    assert(!memcmp(&out, &before, sizeof out));
}

static void line_and_wind(void)
{
    OtPath p = {.kind = OT_LINE, .north = 50., .east = -70.};
    OtTrackSample m = {
        .north = 150., .east = -70., .vn = 50., .ground_speed = 50., .lateral_budget = 5.};
    OtTrack r;
    assert(ot_track(&p, &m, &r) && !r.flags);
    near_value(r.along, 50.);
    near_value(r.lateral, 0.);
    near_value(r.lookahead, 110.);
    for (int hand = -1; hand <= 1; hand += 2) {
        /* Positive error is right of a directed line, so turn left. */
        m.east = p.east + hand * 2.;
        assert(ot_track(&p, &m, &r));
        near_value(r.error, hand * 2.);
        assert(hand * r.intercept < 0. && hand * r.bank < 0. && hand * r.yaw_rate < 0.);
        m.east = p.east;
        m.ve = hand * 1.;
        assert(ot_track(&p, &m, &r) && r.across == m.ve && r.bank * hand < 0.);
        m.ve = 0.;
        m.wind_n = 7.;
        m.wind_e = hand * 8.;
        assert(ot_track(&p, &m, &r) && !r.flags && r.crab * hand < 0.);
        /* Resolve the air vector plus wind back to the ground command. */
        near_value(r.speed_air * cos(r.yaw) + m.wind_n, 50.);
        near_value(r.speed_air * sin(r.yaw) + m.wind_e, 0.);
        near_value(r.lateral, 0.);
        m.wind_n = m.wind_e = 0.;
    }
    p.course = pi / 2.;
    m.vn = 0.;
    m.ve = 50.;
    m.north = p.north + 1.;
    assert(ot_track(&p, &m, &r) && r.bank > 0.);
    near_value(r.error, -1.);
    p.course = pi;
    m.north = p.north;
    m.vn = -50.;
    m.ve = 0.;
    m.wind_e = 5.;
    assert(ot_track(&p, &m, &r) && r.yaw < 0. && r.yaw >= -pi);
    near_value(r.yaw, -pi + atan(.1));
    m.wind_e = 30.;
    m.wind_n = -25.;
    m.ground_speed = 20.;
    assert(ot_track(&p, &m, &r) && (r.flags & OT_WIND_LIMIT));
    near_value(r.crab, .34);
    p.course = 0.;
    m.wind_e = m.wind_n = 0.;
    assert(ot_track(&p, &m, &r) && (r.flags & OT_OUTSIDE_PATH));
    m.vn = 50.;
    m.east = p.east + 500.;
    m.lateral_budget = 1.5;
    assert(ot_track(&p, &m, &r));
    flags(r.flags, OT_OUTSIDE_PATH | OT_BANK_LIMIT);
    near_value(r.intercept, -.60);
    near_value(r.lateral, -1.5);

    reject_track(NULL, &m);
    reject_track(&p, NULL);
    assert(!ot_track(&p, &m, NULL));
    p.curvature = .001;
    reject_track(&p, &m);
    p.kind = OT_TANGENT;
    m.east = p.east;
    m.lateral_budget = 5.;
    m.ground_speed = 50.;
    m.wind_n = 7.;
    m.wind_e = -8.;
    assert(ot_track(&p, &m, &r));
    near_value(r.lateral, 2.5);
    near_value(r.yaw_rate, 2.5 * 43. / (43. * 43. + 8. * 8.));
    m.wind_e = NAN;
    reject_track(&p, &m);
}

static void orbit(void)
{
    OtPath p = {.kind = OT_ORBIT, .north = 50., .east = 100.};
    OtTrackSample m = {.east = 100., .ground_speed = 60., .lateral_budget = 5.};
    OtTrack r;
    for (int hand = -1; hand <= 1; hand += 2) {
        /* At the north rim a clockwise orbit goes east. Measured 50 m/s
         * at 1000 m gives 0.05 rad/s even with a 60 m/s speed request. */
        p.radius = hand * 1000.;
        m.north = p.north + 1000.;
        m.ve = hand * 50.;
        assert(ot_track(&p, &m, &r) && !r.flags);
        near_value(r.course, hand * pi / 2.);
        near_value(r.error, 0.);
        near_value(r.curvature, hand * .001);
        near_value(r.along, 50.);
        near_value(r.across, 0.);
        near_value(r.lateral, hand * 2.5);
        near_value(g * tan(r.bank), r.lateral);
        near_value(r.yaw_rate, hand * .05);
        m.north += 15.;
        assert(ot_track(&p, &m, &r) && r.intercept * hand > 0. && r.lateral * hand > 2.5);
        near_value(r.error, -hand * 15.);
        m.north -= 30.;
        assert(ot_track(&p, &m, &r) && r.intercept * hand < 0. && r.lateral * hand < 0.);
        near_value(r.error, hand * 15.);
    }
    m.north = p.north;
    reject_track(&p, &m);
    m.north += 50.;
    p.radius = 49.99;
    reject_track(&p, &m);
    p.radius = 50.;
    p.curvature = .001;
    reject_track(&p, &m);
}

static OtWingInput cruise(void)
{
    return OtWingInput{.request = {.intent = OT_CRUISE, .path = {.kind = OT_LINE}},
                       .track = {.vn = 62., .ground_speed = 62., .lateral_budget = 5.},
                       .altitude = 100.,
                       .airspeed = 62.,
                       .height_sp = 100.,
                       .density = 1.225,
                       .mass = 2400.,
                       .support = 1.,
                       .tilt_min = 1.53,
                       .tilt_max = 1.53,
                       .tilt_command = 1.53};
}

static OtWingCommand tick(OtWing *s, OtWingInput *x)
{
    OtWingCommand y;
    assert(ot_wing_step(s, x, &y));
    assert(s->started && s->frame == x->request.frame && s->mode == y.mode && s->blend == y.blend);
    assert(y.lateral_blend >= 0. && y.lateral_blend <= y.blend);
    assert(y.heading_blend >= 0. && y.heading_blend <= y.blend);
    assert(y.blend >= 0. && y.blend <= 1. && y.thrust_accel >= -2.1 && y.thrust_accel <= 2.5);
    assert(fabs(y.vertical_accel) <= 2. && fabs(y.rate_ff) <= .11);
    ++x->request.frame;
    return y;
}

static OtWing acquire(OtWingInput *x)
{
    OtWing s = {};
    for (unsigned k = 1; k <= 60; ++k) {
        const double last = s.blend;
        OtWingCommand y = tick(&s, x);
        assert(s.stable == k && s.blend > last && s.blend - last <= .003750000001);
        if (k < 60)
            assert(y.mode == OT_TRANSFER && (y.flags & OT_WAIT_STABLE));
        else
            assert(y.mode == OT_WING && !(y.flags & OT_WAIT_STABLE));
    }
    return s;
}

static void reject_step(OtWing *s, const OtWingInput *x)
{
    OtWing prior;
    OtWingCommand out, before;
    memset(&out, 0x3c, sizeof out);
    memcpy(&before, &out, sizeof out);
    memcpy(&prior, s, sizeof prior);
    assert(!ot_wing_step(s, x, &out));
    assert(!memcmp(&before, &out, sizeof out) && !memcmp(&prior, s, sizeof prior));
}

static void invalid(void)
{
    OtWingInput x = cruise();
    x.request.frame = UINT32_MAX - 15u;
    x.height_sp += .5;
    OtWing s = acquire(&x);
    assert(s.frame == 43u && s.power_i > 0. && s.balance_i > 0.);
    OtWingCommand out;
    assert(!ot_wing_step(NULL, &x, &out) && !ot_wing_step(&s, &x, NULL));
    reject_step(&s, NULL);
    OtWingInput bad = x;
    bad.request.frame = s.frame;
    reject_step(&s, &bad);
    bad.request.frame = UINT32_MAX;
    reject_step(&s, &bad);
    bad.request.frame = s.frame + UINT32_C(0x80000000);
    reject_step(&s, &bad);
    bad = x;
    bad.request.intent = OT_INHIBIT + 1u;
    reject_step(&s, &bad);
    bad = x;
    bad.request.path.course = NAN;
    reject_step(&s, &bad);
    bad = x;
    bad.track.lateral_budget = 0.;
    reject_step(&s, &bad);
    bad = x;
    bad.tilt_min = bad.tilt_max + .01;
    reject_step(&s, &bad);
    bad = x;
    bad.pitch_deficit = INFINITY;
    reject_step(&s, &bad);
    assert(tick(&s, &x).mode == OT_WING);
    s.balance_i = NAN;
    reject_step(&s, &x);
}

static void transition(void)
{
    OtWingInput x = cruise();
    OtWing s = {};
    x.request.intent = OT_OUTBOUND;
    x.tilt_min = 1.40;
    OtWingCommand y = tick(&s, &x);
    flags(y.flags, OT_TILT_LAG | OT_WAIT_STABLE);
    assert(!s.stable && y.tilt_ceiling <= x.tilt_command);
    x.tilt_min = x.tilt_max;
    x.track.wind_e = 30.;
    assert((tick(&s, &x).flags & OT_WIND_LIMIT) && !s.stable);
    x.track.wind_e = 0.;
    x.track.east = 200.;
    assert((tick(&s, &x).flags & OT_OUTSIDE_PATH) && !s.stable);
    x.track.east = 0.;
    for (unsigned i = 0; i < 59; ++i)
        assert(tick(&s, &x).mode == OT_TRANSFER);
    assert(s.stable == 59u);
    x.request.frame += 2u;
    x.airspeed = 61.;
    y = tick(&s, &x);
    flags(y.flags, OT_FRAME_GAP | OT_WAIT_STABLE);
    assert(s.mode == OT_TRANSFER && !s.stable && s.accel == 0. && s.tas == 61.);
    for (unsigned i = 0; i < 59; ++i)
        assert(tick(&s, &x).mode == OT_TRANSFER);
    assert(tick(&s, &x).mode == OT_WING);
    assert(s.power_i > 0.);
    ++x.request.frame;
    x.airspeed = 64.;
    y = tick(&s, &x);
    flags(y.flags, OT_FRAME_GAP | OT_RETURN_LATCH);
    assert(y.mode == OT_RELOAD && s.blend == 0. && s.power_i == 0. && s.balance_i == 0.);
    assert(s.tas == 64. && s.accel == 0. && y.tilt_ceiling <= 1.20);
    assert(tick(&s, &x).mode == OT_RELOAD);
    /* Count only consecutive rotor-borne samples toward release. */
    x.request.intent = OT_VERTICAL;
    x.rotor = {1, 1, 1., 1., 25000., .3};
    x.tilt_min = x.tilt_max = x.tilt_command = x.support = 0.;
    x.airspeed = x.track.ground_speed = x.track.vn = 0.;
    for (unsigned i = 0; i < 79; ++i)
        assert(tick(&s, &x).mode == OT_DECELERATE);
    ++x.request.frame;
    assert(tick(&s, &x).mode == OT_DECELERATE && s.vertical == 1u);
    for (unsigned i = 1; i < 79; ++i)
        assert(tick(&s, &x).mode == OT_DECELERATE);
    assert(tick(&s, &x).mode == OT_ROTOR && !s.returning && !s.elapsed);
    x.rotor = {};
    x.request.intent = OT_OUTBOUND;
    assert(tick(&s, &x).mode == OT_ACCELERATE);
}

static void loss_and_timeout(void)
{
    OtWingInput x = cruise();
    x.height_sp += .5;
    const OtWing ready = acquire(&x);
    OtWing s = ready;
    x.support = .60;
    for (unsigned i = 0; i < 19; ++i)
        assert(tick(&s, &x).mode == OT_WING);
    x.support = 1.;
    assert(tick(&s, &x).mode == OT_WING && !s.poor);
    x.support = .60;
    for (unsigned i = 0; i < 19; ++i)
        assert(tick(&s, &x).mode == OT_WING);
    double last = s.blend;
    OtWingCommand y = tick(&s, &x);
    assert(y.mode == OT_RELOAD && s.blend < last);
    flags(y.flags, OT_RETURN_LATCH | OT_LOW_LIFT);

    s = ready;
    x.request.frame = s.frame + 1u;
    x.support = .39;
    assert(tick(&s, &x).mode == OT_RELOAD && s.returning);
    for (unsigned fault = 0; fault < 2; ++fault) {
        s = ready;
        x = cruise();
        x.request.frame = s.frame + 1u;
        if (fault)
            x.degraded = 1;
        else
            x.request.intent = OT_INHIBIT;
        y = tick(&s, &x);
        flags(y.flags, OT_NO_AUTHORITY | OT_RETURN_LATCH);
        assert(y.mode == OT_FALLBACK && s.blend == 0. && s.power_i == 0. && s.balance_i == 0.);
        x.degraded = 0;
        x.request.intent = OT_CRUISE;
        assert(tick(&s, &x).mode == OT_RELOAD && s.returning);
    }
    /* Skipped frames count toward the deadline, not toward acquisition. */
    s = OtWing{};
    x = cruise();
    x.support = 0.;
    assert(tick(&s, &x).mode == OT_ACCELERATE);
    x.request.frame += 8997u;
    y = tick(&s, &x);
    assert(y.mode == OT_ACCELERATE && s.elapsed == 8999u && !s.timed_out);
    y = tick(&s, &x);
    flags(y.flags, OT_TIMED_OUT | OT_RETURN_LATCH);
    assert(y.mode == OT_RELOAD && s.elapsed == 9000u);
    x.support = 1.;
    y = tick(&s, &x);
    flags(y.flags, OT_TIMED_OUT | OT_RETURN_LATCH);
    x.request.intent = OT_VERTICAL;
    x.rotor = {1, 1, 1., 1., 25000., .3};
    x.tilt_min = x.tilt_max = x.tilt_command = x.support = 0.;
    x.airspeed = x.track.ground_speed = x.track.vn = 0.;
    for (unsigned i = 0; i < 79; ++i)
        assert(tick(&s, &x).flags & OT_TIMED_OUT);
    y = tick(&s, &x);
    assert(y.mode == OT_ROTOR && !(y.flags & (OT_TIMED_OUT | OT_RETURN_LATCH)));
}

static void energy(void)
{
    OtWingInput x = cruise();
    OtWing s = {};
    OtWingCommand y = tick(&s, &x);
    near_value(y.energy, 0.);
    near_value(y.thrust_accel, 0.);
    near_value(y.vertical_accel, 0.);
    near_value(y.min_tas * y.min_tas * y.reserve, x.airspeed * x.airspeed);
    /* Axial airspeed is not TAS at nonzero incidence and sideslip. */
    s = OtWing{};
    x.alpha = .1;
    x.beta = -.08;
    x.airspeed = 62. * cos(x.alpha) * cos(x.beta);
    y = tick(&s, &x);
    near_value(y.tas, 62.);
    near_value(y.energy, 0.);
    near_value(y.min_tas * y.min_tas * y.reserve, y.tas * y.tas);
    for (int sign = -1; sign <= 1; sign += 2) {
        /* A height deficit needs both more power and more climb. */
        s = OtWing{};
        x = cruise();
        x.height_sp += sign * .5;
        y = tick(&s, &x);
        near_value(y.energy, sign * .5 * g);
        near_value(y.balance, y.energy);
        assert(sign * y.thrust_accel > 0. && sign * y.vertical_accel > 0.);
        assert(sign * s.power_i > 0. && sign * s.balance_i > 0.);
        s = OtWing{};
        x.thrust_deficit = x.pitch_deficit = sign * 151.;
        y = tick(&s, &x);
        flags(y.flags, OT_POWER_LIMIT | OT_PITCH_LIMIT);
        assert(s.power_i == 0. && s.balance_i == 0.);
        x.thrust_deficit = x.pitch_deficit = -sign * 151.;
        tick(&s, &x);
        assert(sign * s.power_i > 0. && sign * s.balance_i > 0.);

        /* At the same height, a speed deficit should instead lower lift. */
        s = OtWing{};
        x = cruise();
        x.track.ground_speed += sign * .5;
        y = tick(&s, &x);
        near_value(y.energy, .5 * (x.track.ground_speed * x.track.ground_speed - 62. * 62.));
        near_value(y.balance, -y.energy);
        assert(sign * y.thrust_accel > 0. && sign * y.vertical_accel < 0.);
        x.beta = sign * .16;
        y = tick(&s, &x);
        assert(y.slip.flags & OT_SLIP_DISABLED);
        near_value(y.rate_ff, y.track.yaw_rate);
        x = cruise();
        s = acquire(&x);
        x.gyro_valid = 1u;
        x.beta = sign * .16;
        y = tick(&s, &x);
        assert((y.slip.flags & OT_SLIP_ACTIVE) && (y.slip.flags & OT_SLIP_SLEW));
        near_value(y.rate_ff, sign * .0005);
    }
    s = OtWing{};
    x = cruise();
    x.track.ground_speed = 30.;
    y = tick(&s, &x);
    assert((y.flags & OT_LOW_SPEED) && y.tas_sp > y.min_tas);
    x.request.intent = OT_INBOUND;
    y = tick(&s, &x);
    assert(y.mode == OT_RELOAD && s.returning);
    near_value(y.tas_sp, 30.);
}

static void protection(void)
{
    OtWingInput x = cruise();
    OtWing s = acquire(&x);
    x.airspeed = 50.;
    x.height_sp += 1.;
    OtWingCommand y = tick(&s, &x);
    flags(y.flags, OT_LOW_SPEED | OT_PITCH_LIMIT);
    assert(y.thrust_accel >= 1.6 && y.climb_demand <= 0.);
    x.airspeed = 62.;
    assert(tick(&s, &x).flags & OT_LOW_SPEED);
    assert(s.recovery == 1u);
    x.climb = -2.1;
    assert((tick(&s, &x).flags & OT_LOW_SPEED) && !s.recovery);
    x.climb = 0.;
    for (unsigned i = 1; i < 200; ++i)
        assert(tick(&s, &x).flags & OT_LOW_SPEED);
    assert(!(tick(&s, &x).flags & OT_LOW_SPEED) && !s.protection);

    /* Prime at the speed boundary. An overspeed combined with high
     * incidence or sink must shed authority and prioritize braking. */
    x = cruise();
    x.airspeed = 78.;
    const OtWing ready = acquire(&x);
    for (unsigned sink = 0; sink < 2; ++sink) {
        s = ready;
        x = cruise();
        x.request.frame = s.frame + 1u;
        x.airspeed = 80.;
        if (sink) {
            x.climb = -3.;
            x.height_sp += 2.;
            x.thrust_deficit = 200.;
        } else
            x.alpha = .219;
        y = tick(&s, &x);
        flags(y.flags, OT_OVERSPEED | OT_RETURN_LATCH | (sink ? OT_SINK : OT_HIGH_ALPHA));
        assert(y.mode == OT_RELOAD && y.thrust_accel <= -1. && y.tilt_ceiling <= 1.20);
        assert(s.blend < ready.blend && !s.stable);
    }
    /* A conflict in the very first transfer sample must not grant even
     * a single frame of wing authority or announce pending acquisition. */
    s = OtWing{};
    x = cruise();
    x.airspeed = 80.;
    x.alpha = .219;
    y = tick(&s, &x);
    flags(y.flags, OT_OVERSPEED | OT_HIGH_ALPHA | OT_RETURN_LATCH);
    assert(y.mode == OT_RELOAD && !(y.flags & OT_WAIT_STABLE) && !s.stable && s.blend == 0.);
}

static void repeated_readback_holds_transfer()
{
    auto x = cruise();
    OtWing s{};
    x.request.intent = OT_OUTBOUND;
    for (unsigned i = 0; i < 59u; ++i)
        assert(tick(&s, &x).mode == OT_TRANSFER);
    const auto before = s;

    x.request.repeated_feedback = 1u;
    const auto held = tick(&s, &x);
    assert(held.mode == OT_TRANSFER && s.stable == 59u);
    assert(held.blend == before.blend && held.lateral_blend == before.lateral_blend &&
           held.heading_blend == before.heading_blend);
    assert(held.tilt_ceiling <= x.tilt_command);

    // Air data may still expose a loss of support on the next frame.
    auto weak = x;
    auto unloading = s;
    weak.support = .50;
    const auto reduced = tick(&unloading, &weak);
    assert(!unloading.stable && reduced.blend < held.blend);
    assert(reduced.lateral_blend < held.lateral_blend && reduced.heading_blend < held.heading_blend);
    assert(reduced.tilt_ceiling <= held.tilt_ceiling);

    x.request.repeated_feedback = 0u;
    const auto acquired = tick(&s, &x);
    assert(acquired.mode == OT_WING && s.stable == 60u);
    assert(acquired.blend > held.blend && acquired.blend - held.blend <= .003750000001);
    assert(acquired.tilt_ceiling > held.tilt_ceiling);
}

int main(void)
{
    static const char *const names[] = {"rotor",  "accelerate", "transfer", "wing",
                                        "reload", "decelerate", "fallback"};
    for (unsigned i = 0; i < sizeof names / sizeof *names; ++i)
        assert(!strcmp(ot_wing_mode(i), names[i]));
    assert(!strcmp(ot_wing_mode(OT_FALLBACK + 1u), "unknown"));
    line_and_wind();
    orbit();
    invalid();
    transition();
    repeated_readback_holds_transfer();
    loss_and_timeout();
    energy();
    protection();
    puts("Wing control checks passed");
    return 0;
}
