/* SPDX-License-Identifier: GPL-3.0-or-later
 * Host-only monitor for synthetic power, tilt and ground indications.
 * Thresholds are test fixtures, not ratings or approved flight limits. */
#include "guards10.h"
#include <limits.h>
#include <math.h>
#include <stddef.h>

static const double continuous_kw = 900.0;
static const double peak_kw = 1000.0;
static const double cool_kw = 800.0;
static const double max_tilt = 1.5707963267948966; /* pi/2 rad */
static const double sensor_margin = 0.020;
static const double max_pair_delta = 0.040;
static const double direction_deadband = 0.001;
static const double max_reverse = 0.002;

void g10_reset(G10State *s)
{
    if (s != NULL) *s = (G10State){ .initialized = true, .bad_index = UINT_MAX };
}

static unsigned reject(G10State *s, unsigned reason, unsigned index)
{
    s->latched = true;
    s->reason = reason;
    s->bad_index = index;
    s->ground_confirmed = false;
    s->ground_frames = 0U;
    return reason;
}

/* One debt counter per zone. A short dip never clears accumulated peak use. */
static unsigned power(G10State *pending, unsigned zone, double kw)
{
    if (!isfinite(kw) || kw < 0.0 || kw > peak_kw) return G10_POWER;
    unsigned *used = &pending->peak_frames[zone];
    unsigned *credit = &pending->cool_frames[zone];
    if (kw > continuous_kw) {
        if (*used >= G10_PEAK_FRAMES) return G10_PEAK;
        ++*used;
        *credit = 0U;
    } else if (kw <= cool_kw && *used > 0U) {
        if (++*credit == G10_COOL_FRAMES) {
            --*used;
            *credit = 0U;
        }
    } else {
        *credit = 0U;
    }
    return G10_OK;
}

/* Commands represent the just-sampled interval. Track best measured progress
 * in one direction so a series of small reversals cannot evade the limit. */
static unsigned tilt(G10State *pending, unsigned i, double actual, double target)
{
    if (!isfinite(actual) || !isfinite(target) ||
        actual < -sensor_margin || actual > max_tilt + sensor_margin ||
        target < 0.0 || target > max_tilt) return G10_TRAVEL;
    if (pending->next == 0U) {
        pending->previous[i] = actual;
        pending->progress[i] = actual;
        return G10_OK;
    }
    const double gap = target - pending->previous[i];
    const int sign = gap > direction_deadband ? 1 : (gap < -direction_deadband ? -1 : 0);
    if (sign != pending->direction[i]) pending->progress[i] = pending->previous[i];
    const double advance = (double)sign * (actual - pending->progress[i]);
    if (advance < -max_reverse) return G10_REVERSE;
    if (sign == 0 || advance > 0.0) pending->progress[i] = actual;
    pending->direction[i] = sign;
    pending->previous[i] = actual;
    return G10_OK;
}

static void ground(G10State *pending, const G10Input *in)
{
    const unsigned mask = in->ground_mask;
    const unsigned count = (mask & 1U) + ((mask >> 1U) & 1U) + ((mask >> 2U) & 1U);
    if (count >= 2U && in->pilot_idle) {
        if (pending->ground_frames < G10_GROUND_FRAMES) ++pending->ground_frames;
    } else {
        pending->ground_frames = 0U;
    }
    pending->ground_confirmed = pending->ground_frames == G10_GROUND_FRAMES;
}

unsigned g10_step(G10State *s, unsigned frame, const G10Input *input)
{
    if (s == NULL) return G10_ARGUMENT;
    if (s->latched) return s->reason;
    if (!s->initialized || input == NULL) return reject(s, G10_ARGUMENT, UINT_MAX);
    if (frame != s->next || frame == UINT_MAX) return reject(s, G10_SEQUENCE, UINT_MAX);
    if (input->ground_mask > 7U) return reject(s, G10_GROUND_INPUT, UINT_MAX);

    G10State pending = *s;
    for (unsigned i = 0; i < 4U; ++i) {
        const unsigned result = power(&pending, i, input->power_kw[i]);
        if (result != G10_OK) return reject(s, result, i);
    }
    for (unsigned i = 0; i < 6U; ++i) {
        const unsigned result = tilt(&pending, i, input->tilt[i], input->tilt_command[i]);
        if (result != G10_OK) return reject(s, result, i);
    }
    for (unsigned left = 0; left < 3U; ++left) {
        const unsigned right = left + 3U;
        if (fabs(input->tilt[left] - input->tilt[right]) > max_pair_delta ||
            fabs(input->tilt_command[left] - input->tilt_command[right]) > max_pair_delta)
            return reject(s, G10_DIFFERENTIAL, left);
    }
    ground(&pending, input);
    pending.next = frame + 1U;
    *s = pending;
    return G10_OK;
}
