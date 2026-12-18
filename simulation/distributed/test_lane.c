/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "nodes.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static D13Sample hover(void)
{
    F11World world;
    f11_defaults(&world);
    D13Sample s = {0};
    assert(f11_reset(&s.stimulus, &world));
    return s;
}

static void exercise_profile(void)
{
    D13Sample sample = hover();
    F11Sense m = {.feedback = sample.stimulus.actual, .mass = 2400., .density = 1.225,
                  .winding = .5};
    m.nav.q[0] = 1.;
    F11Law base = {0}, profile = {0};
    F11Target target = {0};
    F11Action a = {0}, b = {0};
    assert(f11_control(&base, &m, &target, &a));
    assert(f11_control_profile(&profile, &m, &target, 0., &b));
    assert(m11_commands_equal(&a.command, &b.command));
    assert(fabs(b.force_goal - m.mass * F11_G) < 1.e-6);
    const double invalid[] = {NAN, INFINITY, -.500001, .500001};
    for (unsigned i = 0; i < sizeof invalid / sizeof invalid[0]; ++i) {
        assert(!f11_control_profile(&profile, &m, &target, invalid[i], &b));
        assert(profile.steps == 1 && m11_commands_equal(&a.command, &b.command));
    }
    for (int i = -1; i <= 1; i += 2) {
        double u = .5 * (double)i;
        assert(f11_control_profile(&profile, &m, &target, u, &b));
        assert(f11_recheck(&m, &b));
        assert(fabs(b.force_goal - m.mass * (F11_G + u)) < 1.e-6);
    }
    /* Feedback and feedforward share a clamp. */
    target.altitude = 5.;
    assert(f11_control_profile(&profile, &m, &target, .5, &b));
    assert(fabs(b.force_goal - m.mass * (F11_G + 2.)) < 1.e-6);
}

static void execution(void)
{
    D13Lane a, b;
    N12Packet wire[2];
    D13Sample s = hover();
    assert(!d13_start(&a, 3, 1, 0) && !d13_start(&a, 1, 0, 0));
    assert(d13_start(&a, 1, 1, 0) && d13_start(&b, 2, 1, 0));
    s.flags = D13_NO_TRACKER;
    assert(d13_tick(&a, &s, wire) == D13_INVALID && a.next == 0);
    s.flags = 0;
    s.frame = 1;
    assert(d13_tick(&a, &s, wire) == D13_INVALID && !a.next && !b.next);
    for (unsigned k = 0; k < 35; ++k) {
        s.frame = k;
        s.flags = k == 7 ? D13_LATE_TASK : 0;
        assert(d13_tick(&a, &s, wire) == (k < 7 ? D13_SENT : D13_INHIBITED));
        s.flags = 0;
        assert(d13_tick(&b, &s, wire) == D13_SENT);
        N12Inbox rx;
        assert(n12_open(&rx, 1, k));
        for (unsigned path = 0; path < 2; ++path)
            assert(n12_receive(&rx, 2, path, k * N12_PERIOD_US + N12_RELEASE_US + 50u,
                               wire[path].b, N12_BYTES) == N12_OK);
    }
    assert(d13_start(&a, 1, 2, 35));
    s.frame = 35;
    s.flags = D13_CHECK_HEIGHT;
    assert(d13_tick(&a, &s, wire) == D13_SENT && a.height_source == D13_UNAVAILABLE);
    assert(a.ticks == 1 && b.ticks == 35 && a.law.steps == 1 && b.law.steps == 35);
    /* Level segment after the climb. An existing decaying acceleration
     * must reach exact zero without relying on flush-to-zero mode. */
    assert(d13_start(&b, 0, 1, 3000));
    b.climb_accel = 1.e-14;
    s.flags = D13_FEED_FORWARD;
    s.frame = 3000;
    (void)d13_tick(&b, &s, wire);
    assert(b.climb_accel == 0.);
}

static void crosscheck(void)
{
    D13Sample s = hover();
    D13Lane a;
    N12Packet wire[2];
    assert(d13_start(&a, 0, 1, 0));
    for (unsigned k = 0; k < 65; ++k) {
        s.frame = k;
        s.flags = D13_CHECK_HEIGHT | (k == 56 ? D13_NO_TRACKER : 0);
        s.down_bias_m = (k >= 40 && k <= 49) ? .10 : 0.;
        assert(d13_tick(&a, &s, wire) == D13_SENT);
        unsigned expected = k < 49 ? D13_PRIMARY : k < 56 ? D13_REFERENCE : D13_UNAVAILABLE;
        assert(a.height_source == expected);
        N12Inbox rx;
        assert(n12_open(&rx, 1, k));
        assert(n12_receive(&rx, 0, 0, k * N12_PERIOD_US + N12_RELEASE_US, wire[0].b, N12_BYTES) == N12_OK);
        assert(rx.offers[0].nav.p[2] == (expected == D13_REFERENCE ? 0. : a.primary_down));
    }
}

int main(void)
{
    exercise_profile();
    execution();
    crosscheck();
    puts("Isolated lane, latched veto, reference lockout and acceleration profile passed");
    return 0;
}
