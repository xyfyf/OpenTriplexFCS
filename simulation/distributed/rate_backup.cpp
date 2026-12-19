/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic, lane-local comparison of two rates, tracker displacement and
 * inertial increments. A backup is admissible for a bounded interval after
 * a simultaneous step. It never clears a navigation fault or a voter block. */
#include "nodes.h"
#include <math.h>

static void stop(D13RateBackup *s, bool recovered)
{
    bool active = s->age != 0u;
    *s = D13RateBackup{.refusal = active && !recovered, .recovered = active && recovered};
}

static void check_pair(D13RateBackup *s, D13RateSample x)
{
    s->ready = s->refusal = s->recovered = false;
    if (!(fabs(x.primary) <= 15. && fabs(x.doppler) <= 15. && fabs(x.down) <= 250. &&
          fabs(x.primary - x.doppler) <= .05)) {
        stop(s, false);
        return;
    }
    const D13RateSample y = s->last;
    const bool continuous = y.valid && x.tick == y.tick+1;
    const double delta = .5*F11_DT*(x.accel + y.accel);
    if (!s->age) {
        double primary = x.primary - y.primary - delta;
        double doppler = x.doppler - y.doppler - delta;
        bool step = continuous && s->clean == D13_RATE_WINDOW && !x.trusted &&
                    fabs(primary) > .205 && fabs(doppler) > .205 && fabs(primary-doppler) <= .045;
        if (!step) {
            bool follows = continuous && fabs(primary) <= .045 && fabs(doppler) <= .045 &&
                           fabs(x.down - y.down - .5*F11_DT*(x.doppler + y.doppler)) <= .003;
            if (!x.trusted) s->clean = 0;
            else if (!follows) s->clean = 1;
            else if (s->clean < D13_RATE_WINDOW) s->clean++;
            s->last = x;
            return;
        }
        s->velocity = y.doppler;
        s->down = y.down;
        s->initial_error = doppler;
        s->residual[0] = 0.;
    }
    if (!continuous || s->age >= D13_RATE_LIMIT) {
        stop(s, false);
        return;
    }

    /* Integrate acceleration from the last accepted rate. The tracker
     * must close both the last displacement and a rolling 200 ms interval.
     * Keep the correction separate so it cannot move its own reference. */
    double next = s->velocity + delta;
    double dz = .5*F11_DT*(s->velocity + next);
    s->velocity = next;
    s->down += dz;
    double residual = x.down - s->down;
    unsigned slot = ++s->age % D13_RATE_WINDOW;
    double change = residual - s->residual[slot];
    if (!(fabs(next) < 15. && fabs(x.down - y.down - dz) <= .003 &&
          fabs(residual) <= .003 + .00004*s->age &&
          (s->age < D13_RATE_WINDOW || fabs(change) <= .007))) {
        stop(s, false);
        return;
    }
    if (s->age >= D13_RATE_WINDOW)
        s->correction += .1*(change/(static_cast<double>(D13_RATE_WINDOW)*F11_DT) - s->correction);
    s->output = next + s->correction;
    s->residual[slot] = residual;
    if (fabs(x.primary - s->output) <= .05 && fabs(x.doppler - s->output) <= .05) {
        stop(s, true);
        return;
    }
    if (!(fabs(s->output) < 15. && fabs(x.doppler - s->output - s->initial_error) <= .05 &&
          fabs(x.primary - s->output - s->initial_error) <= .10)) {
        stop(s, false);
        return;
    }
    s->last = x;
    s->ready = s->age >= 3u;
}

void d13_rate_backup(D13RateBackup *s, D13RateSample x)
{
    /* Both rates may recover simultaneously after drifting together.
     * A recent agreement window alone cannot tell that from a new fault.
     * Never start a fresh inertial integral in the middle of the route. */
    bool first = x.tick == 0u;
    bool continuous = first ?
        x.trusted && fabs(x.primary) <= .05 && fabs(x.doppler) <= .05 && fabs(x.down) <= .01 :
        s->anchored && x.tick == s->last_tick+1u;
    if (!x.valid || !continuous || !(fabs(x.accel) < 35.)) {
        stop(s, false);
        return;
    }
    double velocity = first ? x.doppler : s->integrated + .5*F11_DT*(s->last_accel + x.accel);
    if (!(fabs(velocity) < 15.)) {
        stop(s, false);
        return;
    }
    check_pair(s, x);
    if (!s->age && !(fabs(velocity-x.doppler) <= .045 && fabs(velocity-x.primary) <= .05))
        s->clean = 0;
    s->anchored = true;
    s->integrated = velocity;
    s->last_tick = x.tick;
    s->last_accel = x.accel;
}
