/* SPDX-License-Identifier: GPL-3.0-or-later
 * Direct fixed sensor input to the mission supervisor. No plant stepping. */
#include "mission_internal.h"
#include "flight_profile11.h"
#include <math.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#ifdef NDEBUG
#error Test assertions required
#endif

static M11Run run;
static M11Input input;
static M11Record record;
static F11Actuators trim;

static void start(double turn)
{
    memset(&run, 0, sizeof run);
    input = M11Input{.cruise_mps = 60., .turn_rad = turn, .managed = true};
    run.managed = true;
    run.cruise_setting = input.cruise_mps;
    run.turn_rad = turn;
    for (unsigned i = 0; i < 6; i++) {
        trim.thrust[i] = 740.;
        trim.tilt[i] = F11_HALF_PI;
    }
    trim.surface[2] = trim.surface[3] = .11;
    run.last_command = trim;
    for (unsigned i = 0; i < 3; i++)
        run.law[i].pitch_ref = .13;
}

/* A measured trim on the current tangent. Reflecting the east axis
 * exercises both signs of the heading bound with the same airspeed. */
static unsigned select_at(unsigned frame, unsigned measured, unsigned low_support)
{
    run.next = input.frame = frame;
    record = M11Record{.frame = frame, .selected = M11_NONE};
    F11Target *t = &record.target;
    assert(m11_reference(frame, input.cruise_mps, t, &record.phase));
    assert(record.phase == M11_CRUISE && f11_profile(&run, &input, &record));
    m11_route(&run, &record);
    const double side = run.turn_rad == 0. ? 0. : copysign(1., run.turn_rad);
    const double yaw = .69 * side, pitch = .13;
    F11Sense m = {
        .feedback = trim, .density = 1.225, .mass = 2400., .wing_fraction = .98, .winding = .5};
    m.nav.p[0] = t->path_n;
    m.nav.p[1] = t->path_e;
    m.nav.p[2] = -t->altitude;
    m.nav.v[0] = t->speed * cos(t->course);
    m.nav.v[1] = t->speed * sin(t->course);
    m.wind[0] = side == 0. ? 0. : 11.;
    m.wind[1] = -14. * side;
    m.nav.q[0] = cos(.5 * yaw) * cos(.5 * pitch);
    m.nav.q[1] = -sin(.5 * yaw) * sin(.5 * pitch);
    m.nav.q[2] = cos(.5 * yaw) * sin(.5 * pitch);
    m.nav.q[3] = sin(.5 * yaw) * cos(.5 * pitch);
    m.speed =
        cos(pitch) * ((m.nav.v[0] - m.wind[0]) * cos(yaw) + (m.nav.v[1] - m.wind[1]) * sin(yaw));
    M11Candidates c = {.measured = measured};
    for (unsigned i = 0; i < 3; i++) {
        c.sense[i] = m;
        if (low_support & (1u << i))
            c.sense[i].wing_fraction = .30;
        c.pitot[i] = c.reference[i] = m.speed;
    }
    unsigned status = m11_select_lane(&run, &input, &c, &record, NULL);
    if (status == M11_OK)
        run.last_command = record.action.command;
    return status;
}

static void reacquisition(void)
{
    start(0.);
    for (unsigned k = 11200; k < 11265; k++)
        assert(select_at(k, 7, 0) == M11_OK);
    assert(record.wing_votes == 7u);
    for (unsigned i = 0; i < 3; i++) {
        unsigned bit = 1u << i;
        for (unsigned age = 0; age < 500u; age++) {
            unsigned frame = 11265u + 500u * i + age;
            assert(select_at(frame, age ? 7u : 7u ^ bit, 0) == M11_OK);
            assert(!record.return_votes && !run.return_requested);
            if (age <= 20u) {
                assert(record.votes == (7u ^ bit) && run.quarantined == bit);
                if (age)
                    assert(run.law[i].wing.mode == OT_TRANSFER && !run.good[i]);
            }
        }
        assert(!run.quarantined && record.votes == 7u && record.wing_votes == 7u);
    }
}

static void disagreement(void)
{
    start(0.);
    for (unsigned k = 11200; k < 11265; k++)
        assert(select_at(k, 7, 0) == M11_OK);
    assert(select_at(11265, 6, 0) == M11_OK);
    for (unsigned k = 11266; k < 11293; k++)
        assert(select_at(k, 7, 0) == M11_OK);
    /* A second dropout cannot borrow a vote from the first recovering lane. */
    assert(select_at(11293, 5, 0) == M11_QUORUM);

    start(0.);
    for (unsigned k = 11200; k < 11265; k++)
        assert(select_at(k, 7, 0) == M11_OK);
    assert(select_at(11265, 7, 1) == M11_OK);
    assert(record.votes == 6u && run.quarantined == 1u && !run.return_requested);
    assert(select_at(11266, 7, 7) == M11_OK);
    assert(record.return_votes == 6u && run.return_requested);
}

static void heading(double sign)
{
    start(.53 * sign);
    for (unsigned k = 12400; k < 13000; k++) {
        assert(select_at(k, 7, 0) == M11_OK && record.votes == 7u);
        assert(fabs(record.action.yaw_ref) <= .64);
    }
    assert(record.action.wing.mode == OT_WING);
    assert(record.action.yaw_ref == sign * .64);
    assert(record.action.wing.flags & OT_WIND_LIMIT);
}

int main(void)
{
    reacquisition();
    disagreement();
    heading(1.);
    heading(-1.);
    puts("PASS managed mission voter, reacquisition, protection and heading limits");
    return 0;
}
