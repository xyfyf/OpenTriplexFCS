/* SPDX-License-Identifier: GPL-3.0-or-later
 * Closed-loop fault boundaries, independent of the CLI experiment scorer. */
#include "mission11.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#ifdef NDEBUG
#error "Recovery checks require active assertions"
#endif

static M11Run state;
static M11Input begin(double mass, unsigned layout)
{
    M11Input in = {.substeps = 2, .cruise_mps = 62.};
    f11_defaults(&in.world);
    in.world.mass = mass;
    in.world.layout = layout;
    assert(m11_init(&state, &in.world));
    return in;
}

static void check_selected(void)
{
    M11Record *r = &state.last;
    assert(r->selected < 3u && r->votes & (1u << r->selected));
    assert(m11_commands_equal(&r->action.command, &state.last_command));
#if defined(OT_RATE_PID) && OT_RATE_PID
    static const double inertia[3] = {4800., 6200., 8700.};
    const OtRate *rate = &state.law[r->selected].rate;
    assert(rate->primed && rate->frame == r->frame);
    for (unsigned j = 0; j < 3; ++j)
        assert(fabs(rate->shortfall[j] * inertia[j] - r->action.residual[j + 1]) < 1.e-8);
#endif
}

static void inbound(unsigned station, unsigned onset)
{
    M11Input in = begin(2400., 0);
    unsigned steps = 0;
    double last = 0., derivative = 0., min_air = 100.;
    for (unsigned k = 0; k < M11_FRAMES; ++k) {
        in.frame = k;
        if (k >= onset)
            in.world.failed = 1u << station;
        assert(m11_step(&state, &in) == M11_OK);
        check_selected();
        const M11Record *r = &state.last;
        if (!state.diverted)
            continue;
        const F11Target *t = &r->target;
        if (!steps) {
            F11Target nominal;
            unsigned phase;
            assert(m11_reference(k, 62., &nominal, &phase));
            assert(k == onset + 3u && nominal.acceleration < -1.);
            assert(fabs(t->acceleration - nominal.acceleration) < 1.e-10);
        } else {
            /* The end of the nominal cubic can fall inside a sample.
             * Integrate that partial frame as two trapezoids. At this
             * join the 5 s correction has already decayed to zero. */
            double observed = (t->speed - last) / F11_DT;
            double elapsed = steps * F11_DT;
            double stop = fmax(5., 1.35 * fabs(state.divert_speed - 31.));
            double active = fmin(1., fmax(0., (stop - elapsed + F11_DT) / F11_DT));
            assert(fabs(observed - .5 * (t->acceleration + derivative) * active) < .0001);
        }
        min_air = fmin(min_air, r->air_mps);
        assert(r->votes == 7 && r->failed == (1u << station) && r->phase == M11_FORWARD);
        assert(state.last_command.thrust[station] == 0. && fabs(r->vertical_error) < .1);
        last = t->speed;
        derivative = t->acceleration;
        ++steps;
    }
    assert(steps > 8900 && min_air > (onset < 18000 ? 27. : 24.) && fabs(last - 31.) < 1.e-10 &&
           derivative == 0.);
    assert(!state.limited_ticks);
}

static void retention(unsigned station)
{
    M11Input in = begin(2100., 0);
    double speed = 0., a = 0.;
    unsigned samples = 0;
    for (unsigned k = 0; k < M11_FRAMES; ++k) {
        in.frame = k;
        if (k >= 24400)
            in.world.failed = 1u << station;
        assert(m11_step(&state, &in) == M11_OK);
        check_selected();
        if (!state.holding)
            continue;
        const F11Target *t = &state.last.target;
        if (samples) {
            assert(t->speed <= speed && t->speed >= 0.);
            assert(fabs((t->speed - speed) / F11_DT - .5 * (t->acceleration + a)) < .001);
        } else
            assert(k == 24403u && fabs(t->acceleration) < .1);
        assert(t->acceleration >= -.55 && t->acceleration <= 0.);
        speed = t->speed;
        a = t->acceleration;
        assert(state.last.votes == 7 && state.last_command.thrust[station] == 0.);
        ++samples;
    }
    assert(samples == 3197 && speed == 0. && a == 0.);
    assert(state.withheld_mps < .15 && fabs(state.last.vertical_error) < .02);
}

static void derated(void)
{
    M11Input in = begin(2400., 1);
    unsigned disjoint = 0;
    for (unsigned k = 0; k < M11_FRAMES; ++k) {
        in.frame = k;
        if (k >= 1000)
            in.world.supply_fault = 4;
        assert(m11_step(&state, &in) == M11_OK);
        check_selected();
        if (k >= 1000)
            assert(state.supply_lost == 4u);
        if (state.last.votes != 7)
            ++disjoint;
    }
    assert(disjoint < 20 && !state.aborted && !state.diverted && !state.limited_ticks);
}

int main(void)
{
    inbound(2, 17400);
    inbound(5, 17950);
    inbound(2, 18600);
    retention(1);
    retention(4);
    derated();
    puts("Six constrained-output missions passed");
    return 0;
}
