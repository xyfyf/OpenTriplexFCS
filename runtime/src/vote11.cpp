/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "vote11.h"
#include "tilt_internal.h"
#include <string.h>

static unsigned count(unsigned mask)
{
    unsigned n = 0;
    while (mask) {
        mask &= mask - 1u;
        n++;
    }
    return n;
}
bool m11_offer_valid(const M11Offer *p)
{
    if (!p || !f11_bounds(&p->command) || !valid(p->density, .7, 1.5) || !valid(p->speed, 0., 200.))
        return false;
    double norm = 0.;
    for (unsigned j = 0; j < 4; j++) {
        if (!valid(p->nav.q[j], -1.001, 1.001))
            return false;
        norm += p->nav.q[j] * p->nav.q[j];
    }
    if (!valid(norm, .999, 1.001))
        return false;
    for (unsigned j = 0; j < 3; j++)
        if (!valid(p->nav.p[j], -20000., 20000.) || !valid(p->nav.v[j], -300., 300.) ||
            !valid(p->nav.omega[j], -20., 20.))
            return false;
    return true;
}
bool m11_commands_equal(const F11Actuators *a, const F11Actuators *b)
{
    if (!a || !b)
        return false;
    /* Avoid comparing padding or reading across array bounds. */
    return !memcmp(a->thrust, b->thrust, sizeof a->thrust) &&
           !memcmp(a->tilt, b->tilt, sizeof a->tilt) &&
           !memcmp(a->surface, b->surface, sizeof a->surface);
}
static double distance(const M11Offer c[3], unsigned i, unsigned j)
{
    const F11Actuators *a = &c[i].command, *b = &c[j].command;
    const C10Estimate *x = &c[i].nav, *y = &c[j].nav;
    double score = 0., dot = 0., nx = 0., ny = 0.;
    for (unsigned k = 0; k < 4; k++) {
        dot += x->q[k] * y->q[k];
        nx += x->q[k] * x->q[k];
        ny += y->q[k] * y->q[k];
    }
    /* Compare the absolute cosine of the half-angle. Scaling or flipping
     * a valid quaternion must not change a compatibility decision. */
    if (!valid(nx, .999, 1.001) || !valid(ny, .999, 1.001) || dot * dot < (.9998 * .9998) * nx * ny)
        return -1.;
    for (unsigned k = 0; k < 3; k++)
        if (fabs(x->p[k] - y->p[k]) > .35 || fabs(x->v[k] - y->v[k]) > .2 ||
            fabs(x->omega[k] - y->omega[k]) > .04)
            return -1.;
    for (unsigned k = 0; k < 6; k++) {
        double dt = a->thrust[k] - b->thrust[k], da = a->tilt[k] - b->tilt[k];
        if (fabs(dt) > 250. || fabs(da) > .045)
            return -1.;
        score += dt * dt + 1.e7 * da * da;
    }
    for (unsigned k = 0; k < 4; k++) {
        double ds = a->surface[k] - b->surface[k];
        /* Limit commanded travel and its aerodynamic significance. At low
         * pressure two distinct surface angles can have little authority. */
        double q = .5 * fmax(c[i].density * c[i].speed * c[i].speed,
                             c[j].density * c[j].speed * c[j].speed);
        if (fabs(ds) > .25 || fabs(ds) * fmax(1., q) > 142.)
            return -1.;
        score += 1.e7 * ds * ds;
    }
    return score;
}
/* The receiver and the direct path use the same deterministic comparison.
 * Compare every eligible pair. With two edges use the common vertex,
 * retaining the closer supporting pair. With three use the medoid. */
bool m11_pick(const M11Offer c[3], unsigned eligible, M11Ballot *out)
{
    if (!c || !out || eligible > 7u || count(eligible) < 2u)
        return false;
    for (unsigned i = 0; i < 3; i++)
        if ((eligible & (1u << i)) && !m11_offer_valid(c + i))
            return false;
    double best = 1.e30, score[3] = {};
    unsigned pairs = 0, common = eligible;
    M11Ballot result = {.observed = eligible, .selected = M11_NONE};
    M11Ballot *r = &result;
    for (unsigned i = 0; i < 3; i++)
        for (unsigned j = i + 1; j < 3; j++) {
            unsigned pair = (1u << i) | (1u << j);
            if ((eligible & pair) != pair)
                continue;
            double d = distance(c, i, j);
            if (d < 0.)
                continue;
            pairs++;
            common &= pair;
            score[i] += d;
            score[j] += d;
            if (d < best) {
                r->selected = i;
                r->votes = pair;
                best = d;
            }
        }
    if (!pairs)
        return false;
    if (pairs == 2) {
        if (count(common) != 1u)
            return false;
        for (unsigned i = 0; i < 3; i++)
            if (common == (1u << i))
                r->selected = i;
    }
    if (pairs == 3) {
        r->selected = 0;
        r->votes = 7;
        for (unsigned i = 1; i < 3; i++)
            if (score[i] < score[r->selected])
                r->selected = i;
    }
    r->pairs = pairs;
    *out = *r;
    return true;
}
