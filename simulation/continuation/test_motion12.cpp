/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "cases12.h"
#include "motion12.h"
#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void close_to(double value, double expected, double tolerance)
{
    assert(isfinite(value) && fabs(value - expected) <= tolerance);
}

/* With no thrust and no horizontal airspeed, only gravity and quadratic
 * drag act in the down direction. Independent closed-form reference. */
static void fall(void)
{
    F11World w;
    F11Plant p;
    C12Run r;
    f11_defaults(&w);
    assert(f11_reset(&p, &w));
    p.actual = F11Actuators{};
    const double plane = .75;
    const double k = .5 * w.rho * 2.5 * w.drag_scale / w.mass;
    const double a = sqrt(F11_G * k);
    const double terminal = sqrt(F11_G / k);
    const double event = acosh(exp(k * plane)) / a;
    const unsigned count = (unsigned)ceil(event / F11_DT);
    assert(c12_init(&r, &p, &w, plane, count));
    while (r.status == C12_RUNNING) {
        c12_step(&r, &w, &p.actual, 2);
        double t = r.steps * F11_DT;
        close_to(r.plant.body.p[2], log(cosh(a * t)) / k, 1.e-10);
        close_to(r.plant.body.v[2], terminal * tanh(a * t), 1.e-10);
    }
    /* Coincident horizon and crossing: preserve the crossing. */
    assert(r.status == C12_GROUND && r.steps == count && r.ground_crossed);
    assert(r.first_limit_mask == 0 && r.ground_horizontal_mps == 0.);
    close_to(r.ground_time_s, event, 1.e-5);
    close_to(r.ground_down_mps, terminal * tanh(a * event), 1.1e-4);
    assert(r.ground_time_s > (count - 1u) * F11_DT && r.ground_time_s <= count * F11_DT);
    assert(c12_step(&r, NULL, NULL, 0) == C12_GROUND && r.steps == count);

    assert(c12_init(&r, &p, &w, plane, count - 1u));
    while (r.status == C12_RUNNING) c12_step(&r, &w, &p.actual, 2);
    assert(r.status == C12_HORIZON && !r.ground_crossed && r.plant.body.p[2] < plane);
    assert(c12_step(&r, &w, &p.actual, 2) == C12_HORIZON && r.steps == count - 1u);
}

/* Synthetic yaw inertia is 8700 kg m^2. A balanced hover and 8700 N m
 * give yaw(t) = t^2/2 rad and r(t) = t rad/s, before angle wrapping. */
static void yaw(void)
{
    F11World w;
    F11Plant p;
    C12Run r;
    f11_defaults(&w);
    w.moment[2] = 8700.;
    assert(f11_reset(&p, &w));
    assert(c12_init(&r, &p, &w, .75, 300));
    while (r.status == C12_RUNNING) {
        c12_step(&r, &w, &p.actual, 2);
        double t = r.steps * F11_DT;
        close_to(r.yaw, .5 * t * t, 1.e-10);
        close_to(r.plant.body.omega[2], t, 1.e-10);
        close_to(r.plant.body.p[2], 0., 1.e-10);
    }
    assert(r.status == C12_HORIZON && r.steps == 300 && !r.ground_crossed);
    assert(r.first_limit_mask == C12_YAW && r.first_limit_step == 237);

    /* This trial would exceed the 4 rad/s plant domain. No partial state. */
    p.body.omega[2] = 3.999;
    assert(c12_init(&r, &p, &w, .75, 1));
    assert(c12_step(&r, &w, &p.actual, 16) == C12_NUMERIC && r.steps == 0);
    assert(!r.ground_crossed && !r.first_limit_mask && r.plant.body.omega[2] == 3.999);
    assert(c12_step(&r, &w, &p.actual, 2) == C12_NUMERIC && r.steps == 0);
}

static void mixed_inputs(void)
{
    F11World w;
    F11Plant p;
    C12Run r;
    f11_defaults(&w);
    assert(f11_reset(&p, &w));
    assert(c12_init(&r, &p, &w, .75, 21));
    F11Actuators cmd = p.actual;
    cmd.thrust[1] = 0.;
    cmd.surface[0] = cmd.surface[1] = .1;
    cmd.tilt[2] = cmd.tilt[3] = .1;
    w.failed = 1u;
    w.stuck_surface = 1u;
    w.jammed = 4u;
    for (unsigned i = 0; i < 20; ++i) {
        assert(c12_step(&r, &w, &cmd, 8) == C12_RUNNING);
    }
    double decay = p.actual.thrust[0] * exp(-.1 / w.thrust_tau);
    close_to(r.plant.actual.thrust[0], decay, 2.e-6);
    close_to(r.plant.actual.thrust[1], decay, 2.e-6);
    assert(r.plant.actual.thrust[2] == p.actual.thrust[2]);
    assert(r.plant.actual.surface[0] == 0. && r.plant.actual.surface[1] > 0.);
    assert(r.plant.actual.tilt[2] == 0. && r.plant.actual.tilt[3] > 0.);
    /* Change both fault and command, without any hidden latching. */
    w.failed = 0;
    cmd.thrust[1] = p.actual.thrust[1];
    assert(c12_step(&r, &w, &cmd, 1) == C12_HORIZON);
    assert(r.plant.actual.thrust[0] > decay && r.plant.actual.thrust[1] > decay);
    assert(p.actual.thrust[0] == p.actual.thrust[1]);
}

/* Independent references for an unsaturated first-order actuator. Compare
 * to the exact response, and separately check the number of RK4 steps in
 * each nonempty segment using the scalar RK4 stability polynomial. */
static double lag(double x, double a, double b, double tau, double t)
{
    double mid = a + (x - a) * exp(-t / tau);
    return b + (mid - b) * exp(-(F11_DT - t) / tau);
}

static double rk_lag(double x, double target, double tau, double t, unsigned n)
{
    double z = -t / (tau * n);
    double factor = 1. + z * (1. + z * (.5 + z * (1. / 6. + z / 24.)));
    return target + (x - target) * pow(factor, n);
}

static void latch_response(void)
{
    F11World w;
    F11Plant p;
    f11_defaults(&w);
    assert(f11_reset(&p, &w));
    F11Actuators a = p.actual, b = p.actual;
    a.thrust[1] = 7000.;
    b.thrust[1] = 100.;
    a.tilt[2] = a.tilt[3] = .01;
    b.tilt[2] = b.tilt[3] = .02;
    a.surface[0] = a.surface[1] = -.04;
    b.surface[0] = b.surface[1] = .07;
    w.failed = 1u;
    w.jammed = 4u;
    w.stuck_surface = 1u;
    const unsigned us[] = {0, 1, 1000, 2500, 3300, 3400, 3500, 4999, 5000};
    for (unsigned i = 0; i < sizeof us / sizeof us[0]; ++i) {
        double t = us[i] * 1.e-6;
        for (unsigned n = 1; n <= 16; n *= 2) {
            C12Run r;
            assert(c12_init(&r, &p, &w, .75, 2));
            assert(c12_latched_step(&r, &w, &a, &b, us[i], n) == C12_RUNNING);
            assert(r.steps == 1 && !r.ground_crossed);
            const F11Actuators *x = &r.plant.actual;
            double mid = rk_lag(p.actual.thrust[1], a.thrust[1], w.thrust_tau, t, n);
            close_to(x->thrust[1], rk_lag(mid, b.thrust[1], w.thrust_tau, F11_DT - t, n), 1.e-9);
            assert(x->tilt[2] == 0. && x->surface[0] == 0.);
            if (n == 16) {
                close_to(x->thrust[0], p.actual.thrust[0] * exp(-F11_DT / w.thrust_tau), 2.e-7);
                close_to(x->thrust[1], lag(p.actual.thrust[1], 7000., 100., w.thrust_tau, t), 2.e-7);
                close_to(x->tilt[3], lag(0., .01, .02, w.tilt_tau, t), 1.e-12);
                close_to(x->surface[1], lag(0., -.04, .07, w.surface_tau, t), 1.e-12);
            }
            if (us[i] == 0 || us[i] == 5000) {
                C12Run full;
                assert(c12_init(&full, &p, &w, .75, 2));
                assert(c12_step(&full, &w, us[i] ? &a : &b, n) == C12_RUNNING);
                assert(!memcmp(&full.plant, &r.plant, sizeof r.plant));
                assert(full.limit_mask == r.limit_mask && full.steps == r.steps);
            }
        }
    }
}

/* Only frame endpoints are observed, even for a crossing before the latch.
 * An intervening yaw maximum above the limit does not create a sample. */
static void latch_observation(void)
{
    F11World w;
    F11Plant p;
    C12Run r;
    f11_defaults(&w);
    assert(f11_reset(&p, &w));
    p.actual = F11Actuators{};
    p.body.v[2] = 1.;
    assert(c12_init(&r, &p, &w, .001, 1));
    assert(c12_latched_step(&r, &w, &p.actual, &p.actual, 3500, 2) == C12_GROUND);
    assert(r.steps == 1 && r.ground_crossed && r.ground_time_s < .0035);
    close_to(r.ground_time_s, F11_DT * .001 / r.plant.body.p[2], 1.e-15);
    assert(c12_latched_step(&r, NULL, NULL, NULL, 5001, 0) == C12_GROUND && r.steps == 1);

    assert(f11_reset(&p, &w));
    w.moment[2] = -8700.;
    p.body.q[0] = cos(.699999 / 2.);
    p.body.q[3] = sin(.699999 / 2.);
    p.body.omega[2] = .0025;
    assert(c12_init(&r, &p, &w, .75, 1));
    assert(c12_latched_step(&r, &w, &p.actual, &p.actual, 2500, 2) == C12_HORIZON);
    close_to(r.yaw, .699999, 1.e-10);
    assert(!r.first_limit_mask && !r.limit_mask && r.steps == 1);
}

/* On a failed frame only the status changes, including when the first
 * segment completed before the second exceeded the plant domain. */
static void reject_latch(const C12Run *start, const F11World *w, const F11Actuators *a,
                         const F11Actuators *b, unsigned us, unsigned n, C12Status status)
{
    C12Run r, expected;
    memcpy(&r, start, sizeof r);
    memcpy(&expected, start, sizeof expected);
    expected.status = status;
    assert(c12_latched_step(&r, w, a, b, us, n) == status);
    assert(!memcmp(&r, &expected, sizeof r));
    assert(c12_latched_step(&r, NULL, NULL, NULL, UINT_MAX, 0) == status);
    assert(!memcmp(&r, &expected, sizeof r));
}

static void latch_failures(void)
{
    F11World w;
    F11Plant p;
    C12Run r;
    f11_defaults(&w);
    assert(f11_reset(&p, &w));
    assert(c12_init(&r, &p, &w, .75, 2));
    const F11Actuators *ok = &p.actual;
    F11Actuators bad = p.actual;
    assert(c12_latched_step(NULL, &w, ok, ok, 3500, 2) == C12_INVALID);
    reject_latch(&r, NULL, ok, ok, 3500, 2, C12_INVALID);
    reject_latch(&r, &w, NULL, ok, 0, 2, C12_INVALID);
    reject_latch(&r, &w, ok, NULL, 5000, 2, C12_INVALID);
    bad.thrust[0] = NAN;
    reject_latch(&r, &w, &bad, ok, 0, 2, C12_INVALID);
    bad.thrust[0] = -1.;
    reject_latch(&r, &w, ok, &bad, 5000, 2, C12_INVALID);
    bad.thrust[0] = 7001.;
    reject_latch(&r, &w, ok, &bad, 3500, 2, C12_INVALID);
    reject_latch(&r, &w, ok, ok, 5001, 2, C12_INVALID);
    reject_latch(&r, &w, ok, ok, UINT_MAX, 2, C12_INVALID);
    reject_latch(&r, &w, ok, ok, 3500, 0, C12_INVALID);
    reject_latch(&r, &w, ok, ok, 3500, 17, C12_INVALID);
    r.steps = r.horizon_steps;
    reject_latch(&r, &w, ok, ok, 3500, 2, C12_INVALID);
    r.steps = 0;
    r.ground_down_m = NAN;
    reject_latch(&r, &w, ok, ok, 3500, 2, C12_INVALID);
    r.ground_down_m = p.body.p[2];
    reject_latch(&r, &w, ok, ok, 3500, 2, C12_INVALID);
    r.ground_down_m = .75;
    r.ground_crossed = true;
    reject_latch(&r, &w, ok, ok, 3500, 2, C12_INVALID);
    r.ground_crossed = false;
    r.plant.actual = bad;
    reject_latch(&r, &w, ok, ok, 3500, 2, C12_INVALID);
    r.plant = p;
    r.plant.body.specific_force[2] = NAN;
    reject_latch(&r, &w, ok, ok, 3500, 2, C12_INVALID);

    /* Constant 1 rad/s^2 yaw acceleration reaches 4 rad/s at 1 or 4 ms.
     * Both frames have a 3.5 ms latch and a ground crossing before it. */
    w.moment[2] = 8700.;
    p.body.v[2] = 1.;
    p.body.omega[2] = 3.999;
    assert(c12_init(&r, &p, &w, .001, 2));
    reject_latch(&r, &w, ok, ok, 3500, 4, C12_NUMERIC);
    p.body.omega[2] = 3.996;
    assert(c12_init(&r, &p, &w, .001, 2));
    reject_latch(&r, &w, ok, ok, 3500, 4, C12_NUMERIC);
}

static void boundaries(void)
{
    F11World w;
    F11Plant p;
    C12Run r;
    f11_defaults(&w);
    assert(f11_reset(&p, &w));
    assert(!c12_init(NULL, &p, &w, .75, 1));
    assert(!c12_init(&r, NULL, &w, .75, 1));
    assert(!c12_init(&r, &p, NULL, .75, 1));
    assert(!c12_init(&r, &p, &w, NAN, 1));
    assert(!c12_init(&r, &p, &w, .75, 0));
    assert(c12_step(NULL, &w, &p.actual, 2) == C12_INVALID);
    assert(c12_step(&r, &w, &p.actual, 2) == C12_INVALID && !r.steps);
    assert(c12_init(&r, &p, &w, .75, 1));
    assert(c12_step(&r, &w, &p.actual, 0) == C12_INVALID && !r.steps);
    assert(c12_init(&r, &p, &w, .75, 1));
    assert(c12_step(&r, &w, &p.actual, 17) == C12_INVALID && !r.steps);
    assert(c12_init(&r, &p, &w, .75, 1));
    F11Actuators bad = p.actual;
    bad.thrust[0] = NAN;
    assert(c12_step(&r, &w, &bad, 2) == C12_INVALID && !r.steps);
    assert(c12_init(&r, &p, &w, .75, 1));
    w.failed = 64;
    assert(c12_step(&r, &w, &p.actual, 2) == C12_INVALID && !r.steps);
    w.failed = 0;
    assert(c12_init(&r, &p, &w, 0., 1));
    assert(r.status == C12_GROUND && !r.ground_crossed && !r.steps);
    assert(c12_init(&r, &p, &w, -1., 1));
    assert(r.status == C12_GROUND && !r.ground_crossed && !r.steps);
    p.body.v[2] = 5.;
    assert(c12_init(&r, &p, &w, .75, 1) && !r.first_limit_mask);
    p.body.v[2] = nextafter(5., INFINITY);
    assert(c12_init(&r, &p, &w, .75, 1) && r.first_limit_mask == C12_DOWN_SPEED);
    p.body.v[0] = 20.;
    p.body.v[2] = 6.;
    assert(c12_init(&r, &p, &w, .75, 1));
    assert(r.first_limit_mask == (C12_ALPHA | C12_DOWN_SPEED) && r.first_limit_step == 0);
    assert(c12_step(&r, &w, &p.actual, 2) == C12_HORIZON && r.first_limit_step == 0);
    p.body.specific_force[0] = NAN;
    assert(!c12_init(&r, &p, &w, .75, 1) && r.status == C12_INVALID);
}

/* Snapshot both sides of the refusal. The rejected record may change,
 * while the last committed command, plant and commit count must not. */
static void refusal(const char *name, unsigned exit_frame, unsigned no_pair)
{
    static B12Run b;
    static unsigned char saved[sizeof b];
    S12Case scenario;
    F11World w;
    M11Input input;
    B12Faults faults;
    f11_defaults(&w);
    assert(s12_lookup(name, &scenario) && b12_init(&b, &w, 91));
    for (unsigned k = 0; k < exit_frame; ++k) {
        assert(s12_stimulus(&scenario, k, &input, &faults));
        assert(b12_step(&b, &input, &faults) == B12_OK);
    }
    F11Actuators last = b.flight.last_command;
    unsigned char original[sizeof b.flight.plant];
    memcpy(original, &b.flight.plant, sizeof original);
    assert(s12_stimulus(&scenario, exit_frame, &input, &faults));
    assert(b12_step(&b, &input, &faults) == (no_pair ? B12_NO_PAIR : B12_FLIGHT));
    assert(b.terminal && !b.report.committed && b.report.no_pair == no_pair);
    assert(b.report.control == (no_pair ? M11_DELIVERY : M11_NO_EXIT));
    assert(b.fabric.commits == exit_frame && b.flight.next == exit_frame);
    assert(!memcmp(original, &b.flight.plant, sizeof original));
    assert(m11_commands_equal(&last, &b.flight.last_command));
    memcpy(saved, &b, sizeof saved);
    C12Run r;
    assert(c12_init(&r, &b.flight.plant, &input.world, C12_GROUND_DOWN_M, C12_DEFAULT_STEPS));
    assert(!r.steps && !r.first_limit_mask && r.status == C12_RUNNING);
    while (r.status == C12_RUNNING) {
        assert(s12_stimulus(&scenario, exit_frame + r.steps, &input, &faults));
        assert(input.world.failed == (no_pair ? 0u : 1u));
        c12_step(&r, &input.world, &last, input.substeps);
    }
    assert(!memcmp(saved, &b, sizeof saved));
    assert(!r.ground_crossed);
    if (no_pair) {
        assert(r.status == C12_HORIZON && r.steps == C12_DEFAULT_STEPS);
        assert(!r.first_limit_mask);
    } else {
        /* Passive continuation starts from a different last accepted
         * command with the rate loop enabled. Both profiles must stop at
         * the same body-rate boundary and hit roll first at step 104. */
#if defined(OT_RATE_PID) && OT_RATE_PID
        assert(r.status == C12_NUMERIC && r.steps == 244);
#else
        assert(r.status == C12_NUMERIC && r.steps == 243);
#endif
        assert(r.first_limit_mask == C12_ROLL && r.first_limit_step == 104);
        assert(r.plant.body.p[2] < C12_GROUND_DOWN_M && r.plant.body.omega[0] < -3.98);
    }
}

int main(void)
{
    fall();
    yaw();
    mixed_inputs();
    latch_response();
    latch_observation();
    latch_failures();
    boundaries();
    refusal("loss0", 1003, 0);
    refusal("gap", 200, 16);
    refusal("blackout", 200, 1023);
    puts("Motion checks passed");
    return 0;
}
