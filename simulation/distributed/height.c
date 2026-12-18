/* SPDX-License-Identifier: GPL-3.0-or-later
 * SIL comparison of two vertical rates with local IMU increments.
 * Inputs here are measurements. No event masks, plant or peer state. */
#include "nodes.h"
#include <math.h>

/* Each window includes both endpoints. A gap discards the history.
 * Keep each persistence counter on its own window and rate. */
static unsigned interval(D13History *h, D13MotionPoint now, unsigned span, unsigned index)
{
    if (h->count < span) return 0;
    unsigned start = (h->cursor + D13_LONG_SPAN - span) % D13_LONG_SPAN;
    const D13MotionPoint first = h->window[start];
    double change = .5 * (first.accel + now.accel);
    for (unsigned i = 1; i < span; ++i)
        change += h->window[(start + i) % D13_LONG_SPAN].accel;
    change *= F11_DT;
    double error[] = {now.primary - first.primary - change,
                      now.doppler - first.doppler - change};
    unsigned suspect = 0;
    for (unsigned i = 0; i < 2; ++i) {
        unsigned *count = &h->suspect[index][i];
        if (fabs(error[i]) <= .045) *count = 0;
        else if (*count < 3u) (*count)++;
        if (*count == 3u) suspect |= 1u << i;
    }
    return suspect;
}

static void check_rates(D13Lane *lane, bool measured, double primary, double doppler,
                        double tracker, bool dual)
{
    D13History *h = &lane->history;
    unsigned recent = 0;
    if (lane->quality & D13_ACCEL_VALID) {
        D13MotionPoint p = {primary, doppler, lane->accel};
        recent = interval(h, p, D13_SPAN, 0);
        lane->quality |= recent;
        if (dual) lane->quality |= interval(h, p, D13_LONG_SPAN, 1);
        h->window[h->cursor] = p;
        h->cursor = (h->cursor + 1u) % D13_LONG_SPAN;
        if (h->count < D13_LONG_SPAN) h->count++;
    } else {
        h->count = h->cursor = 0;
        for (unsigned i = 0; i < 2; ++i) h->suspect[i][0] = h->suspect[i][1] = 0;
        if (h->pair) h->veto = true;
    }
    /* The long window may still contain an earlier failure. It can
     * report disagreement or veto the reference, never grant a switch.
     * Require a primary-only short-window discrepancy on the decision
     * frame. No sign or magnitude test alone identifies a failed source. */
    unsigned suspect = lane->quality & (D13_PRIMARY_STEP | D13_DOPPLER_STEP);
    if (suspect & D13_DOPPLER_STEP) h->veto = true;
    double difference = primary - doppler;
    if (h->disagreement < D13_RATE_FRAMES) {
        if (!measured || fabs(difference) <= .05) h->disagreement = 0;
        else if (++h->disagreement == D13_RATE_FRAMES) {
            if (recent == D13_PRIMARY_STEP && !h->veto) {
                h->pair = true;
                h->positive = difference > 0.;
            } else h->veto = true;
        }
    }
    /* Overlapping faults may leave no interval of agreement. A sustained
     * reversal invalidates the original attribution. This can also
     * reject a healthy reference if the primary error itself reverses. */
    bool reverse = h->positive ? difference < -.05 : difference > .05;
    if (!h->pair || !measured || !reverse) h->reversed = 0;
    else if (++h->reversed == D13_RATE_FRAMES) h->veto = true;
    if (h->veto) h->pair = false;
    /* A transient primary fault must not authorize the other pair for
     * the rest of the flight. End the substitution after agreement in
     * position AND speed, without clearing any latched sensor fault.
     * The next disagreement needs evidence of its own. */
    bool agree = h->pair && measured && (lane->quality & D13_ACCEL_VALID) && !suspect &&
                 fabs(difference) <= .05 && fabs(lane->primary_down - tracker) <= .06 &&
                 fabs(lane->primary_down - lane->vertical.integral_m) <= .06;
    if (!agree) h->agreement = 0;
    else if (++h->agreement == D13_RATE_FRAMES) {
        h->pair = false;
        h->renewal_required = true;
        h->agreement = h->disagreement = 0;
    }
}

void d13_height(D13Lane *lane, unsigned flags, unsigned tick, bool measured,
                const V11Pair *pair, C10Estimate *nav)
{
    double down[4] = {lane->primary_down}, rate[3] = {nav->v[2]};
    V11State *s = &lane->vertical;
    if (lane->generation != 1 || v11_observe(s, tick, pair) ||
        v11_compare(s, down, rate, measured ? 1u : 0u)) {
        lane->height_source = D13_UNAVAILABLE;
        return;
    }
    if (flags & D13_RATE_GUARD)
        check_rates(lane, measured, rate[0], s->last_rate, pair->local_down_m.value,
                    (flags & D13_DUAL_WINDOW) != 0);
    if (lane->history.veto) {
        lane->height_source = D13_UNAVAILABLE;
    } else if (measured && lane->history.pair) {
        lane->height_source = D13_REFERENCE;
        lane->quality |= D13_PAIR_USED;
        nav->p[2] = pair->local_down_m.value;
        nav->v[2] = s->last_rate;
    } else if (lane->history.renewal_required) {
        /* An old position latch cannot re-enable the reference by itself.
         * Report new unexplained position divergence instead of hiding it. */
        if (s->divergent & 1u) lane->height_source = D13_UNAVAILABLE;
    } else if (s->latched & 1u) {
        if (measured && fabs(rate[0] - s->last_rate) <= .10) {
            lane->height_source = D13_REFERENCE;
            nav->p[2] = pair->local_down_m.value;
        } else lane->height_source = D13_UNAVAILABLE;
    }
}
