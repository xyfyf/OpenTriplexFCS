/* SPDX-License-Identifier: GPL-3.0-or-later
 * Independent checks for route compilation, measured fix passage and
 * analytic speed profiles. All positions and frame stamps are test inputs. */
#include "route.h"
#include <assert.h>
#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error "Route checks require active assertions"
#endif

static const double pi = 3.14159265358979323846;
static const double stopping = .5 * 40. * (40. / 1.2 + 3.);
#define CLOSE(a, b) assert(fabs((a) - (b)) < 1.e-8)

static OtRoute straight(double length)
{
    return OtRoute{.fix = {{0., 0., 20., 0.}, {length, 0., 20., 0.}},
                   .count = 2,
                   .entry = OT_FROM_CRUISE,
                   .speed = 40.};
}

static OtRoute corner(int hand)
{
    OtRoute r = straight(3600.);
    r.count = 3;
    r.fix[1].radius = 1600.;
    r.fix[2] = OtFix{3600., hand * 3800., 20., 0.};
    return r;
}

static void reject_plan(const OtRoute *route, unsigned reason)
{
    OtPlan p, prior;
    memset(&p, 0x42, sizeof p);
    memcpy(&prior, &p, sizeof prior);
    assert(ot_plan(route, &p) == reason);
    assert(!memcmp(&prior, &p, sizeof p));
}

static void planning(void)
{
    OtPlan p;
    OtRoute r = straight(3000.);
    assert(ot_plan(&r, NULL) == OT_PLAN_INPUT);
    reject_plan(NULL, OT_PLAN_INPUT);
    r.count = OT_MAX_FIXES + 1u;
    reject_plan(&r, OT_PLAN_INPUT);
    r = straight(NAN);
    reject_plan(&r, OT_PLAN_INPUT);
    r = corner(1);
    r.fix[1].radius = nextafter(1280., 0.);
    reject_plan(&r, OT_PLAN_RADIUS);
    r.fix[1].radius = 1280.;
    assert(ot_plan(&r, &p) == OT_PLAN_OK);
    r.fix[2] = OtFix{0., 0., 20., 0.};
    reject_plan(&r, OT_PLAN_REVERSAL);
    r.fix[2].north = 6000.;
    reject_plan(&r, OT_PLAN_RADIUS);
    r = straight(stopping + 29.);
    reject_plan(&r, OT_PLAN_LENGTH);
    r = straight(stopping + 200.);
    r.fix[1].height = 24.; /* 5 s, peak climb 1.5 m/s, excessive acceleration. */
    reject_plan(&r, OT_PLAN_VERTICAL);
    r = straight(stopping + 600.);
    r.fix[1].height = 40.; /* 15 s, peak climb 2.5 m/s. */
    reject_plan(&r, OT_PLAN_VERTICAL);
    r = straight(9000.);
    r.loiter_radius = 1600.; /* Tangency is inside the box, north rim is not. */
    reject_plan(&r, OT_PLAN_BOUNDS);
    r = corner(1);
    r.fix[1].north = r.fix[2].north = 1610.;
    reject_plan(&r, OT_PLAN_LENGTH);

    /* Nine lines, eight turns and one terminal orbit fill the plan. */
    r = straight(0.);
    r.count = OT_MAX_FIXES;
    r.loiter_radius = 1400.;
    for (unsigned i = 0; i < r.count; ++i)
        r.fix[i] = OtFix{500. * i, (i % 2u) * 30., 20., i && i + 1u < r.count ? 1300. : 0.};
    assert(ot_plan(&r, &p) == OT_PLAN_OK && p.count == OT_MAX_LEGS);
    for (unsigned i = 0; i < p.count; ++i)
        assert(p.leg[i].path.kind == (i % 2u ? OT_ORBIT : OT_LINE));
}

static void reject_fix(const OtPlan *plan, OtCursor *s, const OtPosition *x)
{
    OtCursor prior;
    OtSetpoint y, before;
    memcpy(&prior, s, sizeof prior);
    memset(&y, 0x5a, sizeof y);
    memcpy(&before, &y, sizeof before);
    assert(!ot_follow(plan, s, x, &y));
    assert(!memcmp(&prior, s, sizeof prior) && !memcmp(&before, &y, sizeof before));
}

static OtSetpoint sample(const OtPlan *plan, OtCursor *s, const OtPosition *x)
{
    OtSetpoint y;
    assert(ot_follow(plan, s, x, &y));
    assert(s->frame == x->frame && y.request.frame == x->frame);
    assert(y.phase == s->phase && y.leg == s->leg && s->leg < plan->count);
    assert(y.speed >= 0. && y.speed <= 80. && fabs(y.acceleration) <= 3.);
    assert(y.altitude >= 2. && y.altitude <= 80. && fabs(y.climb) <= 2. &&
           fabs(y.climb_accel) <= .5);
    return y;
}

static void admission(void)
{
    OtRoute r = straight(2000.);
    r.count = 3;
    r.fix[2] = OtFix{4000., 0., 20., 0.};
    OtPlan p;
    assert(ot_plan(&r, &p) == OT_PLAN_OK && p.count == 2u);
    OtCursor s = {};
    OtPosition x = {.frame = UINT32_MAX, .vn = -40., .altitude = 20.};
    reject_fix(NULL, &s, &x);
    reject_fix(&p, &s, NULL);
    reject_fix(&p, &s, &x);
    x.vn = 40.;
    x.altitude = 24.;
    reject_fix(&p, &s, &x);
    x.altitude = 20.;
    x.east = 11.;
    reject_fix(&p, &s, &x);
    x.east = 0.;
    assert(sample(&p, &s, &x).phase == OT_ENROUTE);
    reject_fix(&p, &s, &x); /* Duplicate, stale and excessive frame gaps. */
    x.frame = UINT32_MAX - 1u;
    reject_fix(&p, &s, &x);
    x.frame = 200u;
    reject_fix(&p, &s, &x);
    x.frame = 0u;
    x.north = NAN;
    reject_fix(&p, &s, &x);
    x.north = 4001.; /* A single sample cannot consume both lines. */
    reject_fix(&p, &s, &x);
    x.north = 2001.;
    x.vn = -40.;
    reject_fix(&p, &s, &x);
    x.vn = 40.;
    x.east = 36.;
    reject_fix(&p, &s, &x);
    x.east = 3.;
    OtSetpoint y = sample(&p, &s, &x);
    assert(y.leg == 1u && s.clock == 1u);
    CLOSE(y.progress, 1.);
    CLOSE(y.cross_track, 3.);
    ++x.frame;
    x.east = 151.;
    reject_fix(&p, &s, &x);
    x.east = 0.;
    x.brake = 2u;
    reject_fix(&p, &s, &x);
    s.leg = p.count;
    reject_fix(&p, &s, &x);
}

static void tangent_turn(int hand)
{
    OtRoute r = corner(hand);
    OtPlan p;
    assert(ot_plan(&r, &p) == OT_PLAN_OK && p.count == 3u);
    const OtLeg *a = &p.leg[0], *arc = &p.leg[1], *b = &p.leg[2];
    assert(a->path.kind == OT_LINE && arc->path.kind == OT_ORBIT && b->path.kind == OT_LINE);
    CLOSE(a->length, 2000.);
    CLOSE(b->length, 2200.);
    CLOSE(arc->path.north, 2000.);
    CLOSE(arc->path.east, hand * 1600.);
    CLOSE(arc->path.radius, hand * 1600.);
    CLOSE(arc->length, 800. * pi);
    CLOSE(a->end_n, arc->start_n);
    CLOSE(a->end_e, arc->start_e);
    CLOSE(arc->end_n, b->start_n);
    CLOSE(arc->end_e, b->start_e);
    CLOSE(arc->start_course, a->end_course);
    CLOSE(arc->end_course, b->start_course);
    CLOSE(b->start_course, hand * pi / 2.);
    CLOSE(p.braking_distance, stopping);
    CLOSE(b->climb_end, b->length - stopping);

    OtCursor s = {};
    OtPosition x = {.vn = 40., .altitude = 20.};
    assert(sample(&p, &s, &x).leg == 0u);
    x.frame = 200u;
    x.north = 1999.9;
    OtSetpoint y = sample(&p, &s, &x);
    assert(!y.leg && y.request.intent == OT_CRUISE);
    ++x.frame;
    x.north = 2000.1;
    y = sample(&p, &s, &x);
    assert(y.leg == 1u && y.request.path.kind == OT_ORBIT);
    CLOSE(y.progress, 1600. * atan(.1 / 1600.));
    ++x.frame;
    const double mid = 1600. * sqrt(.5);
    x.north = 2000. + mid;
    x.east = hand * (1600. - mid);
    x.vn = 40. * sqrt(.5);
    x.ve = hand * x.vn;
    y = sample(&p, &s, &x);
    CLOSE(y.progress, 400. * pi);
    CLOSE(y.cross_track, 0.);
    ++x.frame;
    x.north = 3600.;
    x.east = hand * 1600.2;
    x.vn = 0.;
    x.ve = hand * 40.;
    y = sample(&p, &s, &x);
    assert(y.leg == 2u && y.request.path.kind == OT_LINE);
    CLOSE(y.progress, .2);
    ++x.frame;
    x.east = hand * (3800. - stopping + .25);
    y = sample(&p, &s, &x);
    assert(y.phase == OT_BRAKE && y.request.intent == OT_INBOUND);
    CLOSE(y.progress, .25);
    CLOSE(y.remaining, stopping - .25);
    CLOSE(s.anchor_e, hand * (3800. - stopping));
    x.east = hand * 3800.;
    x.ve = 0.;
    for (unsigned i = 1; i <= 37; ++i) {
        x.frame += 200u;
        y = sample(&p, &s, &x);
        assert(y.phase == (i < 37 ? OT_BRAKE : OT_HOLD));
    }
    assert(y.request.intent == OT_VERTICAL && y.speed == 0.);
    CLOSE(y.acceleration, 0.);
    ++x.frame;
    x.east += hand * 5.;
    CLOSE(sample(&p, &s, &x).acceleration, -.003);
    ++x.frame;
    x.east -= hand * 10.;
    CLOSE(sample(&p, &s, &x).acceleration, 0.);
}

static void loiter(int hand)
{
    OtRoute r = straight(2000.);
    r.loiter_radius = hand * 1600.;
    OtPlan p;
    assert(ot_plan(&r, &p) == OT_PLAN_OK && p.count == 2u);
    CLOSE(p.leg[1].length, 3200. * pi);
    OtCursor s = {};
    OtPosition x = {.vn = 40., .altitude = 20.};
    sample(&p, &s, &x);
    ++x.frame;
    x.north = 2000.;
    OtSetpoint y = sample(&p, &s, &x);
    assert(y.phase == OT_LOITER && y.request.intent == OT_CRUISE);
    CLOSE(y.request.path.radius, r.loiter_radius);
    ++x.frame;
    x.north = 400.;
    x.east = hand * 1600.;
    x.vn = 0.;
    x.ve = -hand * 40.;
    y = sample(&p, &s, &x);
    assert(y.phase == OT_LOITER);
    CLOSE(y.progress, 2400. * pi);
    CLOSE(y.remaining, 800. * pi);
    ++x.frame;
    x.brake = 1;
    y = sample(&p, &s, &x);
    assert(y.phase == OT_BRAKE && y.request.path.kind == OT_LINE);
    CLOSE(y.request.path.course, -hand * pi / 2.);
    CLOSE(y.request.path.north, x.north);
    CLOSE(y.request.path.east, x.east);
    CLOSE(y.remaining, stopping);
}

static void edge_of_area(void)
{
    /* The circle fits exactly. Its tangent stopping point is inside at
     * 30 degrees and outside at 60 degrees. */
    OtRoute r = straight(8700.);
    r.loiter_radius = 1300.;
    OtPlan p;
    assert(ot_plan(&r, &p) == OT_PLAN_OK);
    OtCursor s = {};
    OtPosition x = {.vn = 40., .altitude = 20.};
    sample(&p, &s, &x);
    x.frame = 1u;
    x.north = 8700.;
    assert(sample(&p, &s, &x).phase == OT_LOITER);
    ++x.frame;
    x.north = 9350.;
    x.east = 1300. * (1. - cos(pi / 6.));
    x.brake = 1u;
    assert(x.north + stopping * cos(pi / 6.) < 10000.);
    OtCursor safe = s;
    assert(sample(&p, &safe, &x).phase == OT_BRAKE);
    x.north = 8700. + 1300. * sin(pi / 3.);
    x.east = 650.;
    assert(x.north + stopping * cos(pi / 3.) > 10000.);
    reject_fix(&p, &s, &x);
    x.brake = 0u;
    assert(sample(&p, &s, &x).phase == OT_LOITER);
}

static void return_in_climb(int sign)
{
    OtRoute r = straight(600. + stopping);
    r.fix[0].height = sign > 0 ? 65. : 17.;
    r.fix[1].height = sign > 0 ? 80. : 2.;
    OtPlan p;
    assert(ot_plan(&r, &p) == OT_PLAN_OK);
    OtPosition x = {.vn = 40., .altitude = r.fix[0].height};
    OtCursor s = {};
    sample(&p, &s, &x);
    ++x.frame;
    x.north = 480.;
    OtSetpoint before = sample(&p, &s, &x);
    CLOSE(before.altitude, r.fix[1].height - sign * .8688);
    CLOSE(before.climb, sign * .768);
    ++x.frame;
    x.brake = 1;
    OtSetpoint y = sample(&p, &s, &x);
    assert(y.phase == OT_BRAKE && sign * y.climb_accel < 0.);
    CLOSE(y.altitude, before.altitude);
    CLOSE(y.climb, before.climb);
    x.brake = 0;
    for (unsigned i = 0; i < 8; ++i) {
        x.frame += 200u;
        before = y;
        y = sample(&p, &s, &x);
        assert(sign * (y.altitude - before.altitude) >= 0. && fabs(y.climb) <= fabs(before.climb));
    }
    CLOSE(y.climb, 0.);
    CLOSE(y.climb_accel, 0.);
}

static void selected_return()
{
    const auto route = straight(3000.);
    OtPlan plan{};
    assert(ot_plan(&route, &plan) == OT_PLAN_OK);
    OtPosition x{.vn = 40., .altitude = 20.};
    OtCursor cursor{};
    sample(&plan, &cursor, &x);
    ++x.frame;
    x.brake = 1;
    auto target = sample(&plan, &cursor, &x);
    assert(target.phase == OT_BRAKE);

    // The selector must not splice a different leg into this brake frame.
    auto mismatched = target;
    ++mismatched.leg;
    assert(!ot_capture_return(&cursor, &x, .1, 50., -.4, 79., 1., &mismatched));
    assert(cursor.entry_speed == 40. && mismatched.leg == 1u);

    for (const double direction : {-1., 1.}) {
        const double height = direction > 0. ? 79. : 3.;
        auto state = cursor;
        auto output = target;
        // At 1 m/s, 0.5 m/s^2 requires exactly one metre to stop.
        assert(!ot_capture_return(&state, &x, .1, 50., -.4, height + .001 * direction, direction,
                                  &output));
        assert(state.entry_speed == 40. && output.altitude == 20.);
        assert(ot_capture_return(&state, &x, .1, 50., -.4, height, direction, &output));
        CLOSE(output.altitude, height);
        CLOSE(output.climb, direction);
        CLOSE(output.climb_accel, -.5 * direction);
        CLOSE(output.speed, 50.);
        CLOSE(output.acceleration, -.4);
        auto position = x;
        position.brake = 0;
        position.frame += 200u;
        output = sample(&plan, &state, &position);
        CLOSE(output.climb, .5 * direction);
        position.frame += 200u;
        output = sample(&plan, &state, &position);
        CLOSE(output.altitude, height + direction);
        CLOSE(output.climb, 0.);
        CLOSE(output.climb_accel, 0.);
    }

    // Zero height is an unused cursor default before braking only.
    cursor.height = 0.;
    ++x.frame;
    reject_fix(&plan, &cursor, &x);
}

static void depart(void)
{
    OtRoute r = straight(3000.);
    r.entry = OT_FROM_HOVER;
    OtPlan p;
    assert(ot_plan(&r, &p) == OT_PLAN_OK);
    CLOSE(p.takeoff_distance, 20. * (40. / 1.8 + 3.));
    OtPosition x = {.altitude = 20.};
    OtCursor s = {};
    OtSetpoint y = sample(&p, &s, &x);
    assert(y.phase == OT_DEPART && y.request.intent == OT_OUTBOUND && y.speed == 0.);
    x.frame = 200u;
    x.brake = 1;
    y = sample(&p, &s, &x);
    assert(y.phase == OT_BRAKE && y.request.intent == OT_INBOUND);
    CLOSE(y.speed, .3);
    CLOSE(y.acceleration, .6);
    x.frame += 200u;
    x.brake = 0;
    y = sample(&p, &s, &x);
    CLOSE(y.speed, .6);
    CLOSE(y.acceleration, 0.);
}

static OtBrake brake(double v, double a, double t)
{
    OtBrake b;
    assert(ot_brake(v, a, t, &b));
    assert(b.speed >= 0. && b.speed <= 80. && fabs(b.acceleration) <= 3.);
    assert(b.distance >= 0. && b.distance <= b.stop_distance + 1.e-10);
    return b;
}

static void reject_brake(double v, double a, double t)
{
    OtBrake b = {3., 4., 5., 6.}, prior;
    memcpy(&prior, &b, sizeof b);
    assert(!ot_brake(v, a, t, &b));
    assert(!memcmp(&prior, &b, sizeof b));
}

/* Check both sides of a join and differentiate distance and speed
 * independently. A velocity clamp cannot hide an acceleration jump. */
static void continuous(double v, double a, double t)
{
    const double h = 1.e-5;
    OtBrake l = brake(v, a, t - h), m = brake(v, a, t), r = brake(v, a, t + h);
    CLOSE(l.stop_distance, r.stop_distance);
    assert(fabs(r.acceleration - l.acceleration) < .001);
    assert(fabs((r.speed - l.speed) / (2. * h) - m.acceleration) < 2.e-5);
    assert(fabs((r.distance - l.distance) / (2. * h) - m.speed) < 2.e-6);
}

static void braking(void)
{
    assert(!ot_brake(0., 0., 0., NULL));
    reject_brake(NAN, 0., 0.);
    reject_brake(40., INFINITY, 0.);
    reject_brake(-.01, 0., 0.);
    reject_brake(40., -3.01, 0.);
    reject_brake(40., 0., 500.01);
    reject_brake(40., 0., -.01);
    reject_brake(72.51, 3., 0.); /* Shedding positive acceleration exceeds 80 m/s. */
    CLOSE(brake(72.5, 3., 5.).speed, 80.);
    const double end = 40. / 1.2 + 3.;
    OtBrake b = brake(40., 0., 3.);
    CLOSE(b.stop_distance, stopping);
    CLOSE(b.distance, 118.2);
    CLOSE(b.speed, 38.2);
    CLOSE(b.acceleration, -1.2);
    b = brake(40., 0., end - 1.);
    CLOSE(b.speed, .2);
    CLOSE(b.acceleration, -.4);
    CLOSE(b.distance, stopping - .4 / 6.);
    continuous(40., 0., 3.);
    continuous(40., 0., end - 3.);
    continuous(40., 0., end);

    b = brake(40., .6, 1.);
    CLOSE(b.speed, 40.3);
    CLOSE(b.distance, 40.2);
    CLOSE(b.acceleration, 0.);
    CLOSE(b.stop_distance, 40.2 + brake(40.3, 0., 0.).stop_distance);
    continuous(40., .6, 1.);
    continuous(40., -.6, 3.);
    continuous(.4, -.4, 1.);
    continuous(.4, -.4, 1.25);
    continuous(3.6, -1.2, 3.);
    CLOSE(brake(.4, -1.e-12, .5).stop_distance, brake(.4, 0., .5).stop_distance);
    CLOSE(brake(.4, 1.e-12, .5).stop_distance, brake(.4, 0., .5).stop_distance);
    b = brake(1.e-6, -3., 0.);
    CLOSE(b.speed, 1.e-6);
    CLOSE(b.acceleration, -3.);
    assert(b.stop_distance > 0.);
    OtBrake stopped = brake(1.e-6, -3., 1.);
    assert(stopped.speed == 0. && stopped.acceleration == 0. &&
           stopped.distance == b.stop_distance);
    assert(brake(0., -1., 0.).stop_distance == 0.);
    b = brake(80., 0., 500.);
    assert(b.speed == 0. && b.acceleration == 0. && b.distance == b.stop_distance);
}

static void endpoint_regressions(void)
{
    // A quintic can round slightly past the upper bound next to the fix.
    OtRoute r = straight(4096. + stopping);
    r.fix[0].height = 16.;
    r.fix[1].height = 80.;
    OtPlan p{};
    assert(ot_plan(&r, &p) == OT_PLAN_OK);
    OtCursor cursor{};
    OtPosition sample = {.vn = 40., .altitude = 16.};
    OtSetpoint target{};
    assert(ot_follow(&p, &cursor, &sample, &target));
    sample.north = 4095.9995904;
    ++sample.frame;
    assert(ot_follow(&p, &cursor, &sample, &target));
    assert(target.altitude <= 80. && target.altitude > 79.999999);

    // Crossing the planned braking gate while the reference is still
    // accelerating must leave the final holding point on the last fix.
    r = straight(1262.);
    r.entry = OT_FROM_HOVER;
    assert(ot_plan(&r, &p) == OT_PLAN_OK);
    cursor = {.started = 1, .phase = OT_DEPART, .clock = 4799};
    sample = {.frame = 1, .north = 1262. - stopping + .05, .vn = 39.55, .altitude = 20.};
    assert(ot_follow(&p, &cursor, &sample, &target));
    assert(target.phase == OT_BRAKE && cursor.entry_accel > .7);
    cursor.clock = 12000;
    cursor.tangent.speed_mps = cursor.tangent.acceleration_mps2 = 0.;
    ++sample.frame;
    sample.north = 1262.;
    sample.vn = 0.;
    assert(ot_follow(&p, &cursor, &sample, &target));
    assert(target.phase == OT_HOLD);
    CLOSE(target.remaining, 0.);
    CLOSE(target.acceleration, 0.);
}

int main(void)
{
    const char *const names[] = {"depart", "enroute", "loiter", "brake", "hold"};
    for (unsigned i = 0; i < sizeof names / sizeof *names; ++i)
        assert(!strcmp(ot_leg_phase(i), names[i]));
    assert(!strcmp(ot_leg_phase(OT_HOLD + 1u), "unknown"));
    planning();
    admission();
    for (int sign = -1; sign <= 1; sign += 2) {
        tangent_turn(sign);
        loiter(sign);
        return_in_climb(sign);
    }
    edge_of_area();
    selected_return();
    depart();
    braking();
    endpoint_regressions();
    puts("Route checks passed");
    return 0;
}
