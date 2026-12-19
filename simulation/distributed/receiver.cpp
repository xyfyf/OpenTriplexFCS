/* SPDX-License-Identifier: GPL-3.0-or-later
 * A local receiver. The observer can compare replies only after every
 * receiver has latched its own effector. No rollback or remote veto. */
#include "nodes.h"

bool d13_open(D13End *end, unsigned index)
{
    if (!end || index >= N12_ENDS) return false;
    *end = D13End{.generation = {1,1,1}, .index = index};
    /* Before any reception use the fixed initial trim of the SIL plant. */
    if (index < F11_STATIONS) end->primary = 2400. * F11_G / static_cast<double>(F11_STATIONS);
    return true;
}

static void accept(D13End *end, N12Inbox *box, const D13Copy *copy, D13Decision *d)
{
    unsigned lane = copy->lane;
    unsigned bit = 1u << lane;
    uint32_t epoch = 0;
    for (unsigned k = 8; k < 12; ++k) epoch = (epoch << 8) | copy->wire.b[k];
    if (!epoch) { d->rejected++; return; }
    /* Try a candidate boot only on a private copy. The OT12 epoch is
     * scoped to one sender here. A valid CRC alone never advances it. */
    N12Inbox trial = *box;
    trial.epoch = epoch;
    if (epoch != end->generation[lane]) {
        trial.path_seen[0] &= ~bit;
        trial.path_seen[1] &= ~bit;
        trial.conflict &= ~bit;
    }
    unsigned status = n12_receive(&trial, lane, copy->path, copy->arrival,
                                  copy->wire.b, N12_BYTES);
    if (status != N12_OK) {
        if (status == N12_TIME || status == N12_FRAME) d->late++;
        if (status == N12_CONFLICT) box->conflict |= bit;
        d->rejected++;
        return;
    }
    if (epoch < end->generation[lane]) {
        d->stale++;
        d->rejected++;
        return;
    }
    if (epoch > end->generation[lane]) {
        end->generation[lane] = epoch;
        end->blocked |= bit;
        end->good[lane] = 0;
        d->generation_change |= bit;
    }
    *box = trial;
}

static void recover(D13End *end, const N12Inbox *box, D13Decision *d)
{
    d->seen = (box->path_seen[0] | box->path_seen[1]) & ~box->conflict;
    /* One lost source and one reboot both require a shadow period.
     * Two excluded sources cannot restart one another. This deliberately
     * exposes loss of liveness after a local two-source outage. */
    end->blocked |= 7u & ~d->seen;
    unsigned anchors = d->seen & ~end->blocked;
    M11Ballot all;
    bool supported = d->seen == 7u && m11_pick(box->offers, 7u, &all) && all.pairs == 3u;
    for (unsigned i = 0; i < N12_LANES; ++i) {
        unsigned bit = 1u << i;
        if (!(end->blocked & bit)) continue;
        if (!supported || anchors != (7u ^ bit)) end->good[i] = 0;
        else if (++end->good[i] == D13_REJOIN) {
            end->blocked &= ~bit;
            end->good[i] = 0;
        }
    }
    d->eligible = d->seen & ~end->blocked;
}

/* Candidate for exactly one missing frame after 20 complete decisions.
 * A missed delivery is not a diagnosis of a processor fault. Compare
 * every new offer with this endpoint's last accepted vector. The ordinary
 * distance bounds are deliberately not widened for flight at speed. */
static bool continuous(const D13End *end, const N12Inbox *box, const D13Decision *d,
                       unsigned deferred)
{
    M11Ballot ballot;
    if (d->generation_change || d->rejected != deferred || d->late != deferred || d->seen != 7u ||
        !m11_pick(box->offers, 7u, &ballot) || ballot.pairs != 3u) return false;
    for (unsigned i = 0; i < N12_LANES; ++i) {
        M11Offer comparison[3] = {end->last, box->offers[i]};
        if (!m11_pick(comparison, 3u, &ballot)) return false;
    }
    return true;
}

/* A missed physical cutoff may leave copies in the next batch. Never mix
 * those bytes into the current inbox. On the first post-gap frame only,
 * check rejects from absent lanes against a disposable previous-frame
 * inbox with the original boot, ingress, age, CRC and consistency checks.
 * This can allow observation to continue, never a command or a vote. */
static unsigned receive_batch(D13End *end, N12Inbox *box, const D13Copy *copies,
                              unsigned count, D13Decision *d)
{
    unsigned deferred = 0;
    unsigned missing = end->blocked;
    N12Inbox prior;
    bool inspect = end->bridge == D13_TWO_CLEAN && end->gap && box->frame &&
                   n12_open(&prior, 1, box->frame - 1u);
    for (unsigned i = 0; i < count; ++i) {
        const D13Copy *copy = &copies[i];
        unsigned rejected = d->rejected;
        accept(end, box, copy, d);
        if (inspect && d->rejected != rejected && (missing & (1u << copy->lane))) {
            prior.epoch = end->generation[copy->lane];
            if (n12_receive(&prior, copy->lane, copy->path, copy->arrival,
                            copy->wire.b, N12_BYTES) == N12_OK) deferred++;
        }
    }
    return deferred;
}

/* The optional two-clean policy needs one surviving source at the gap.
 * At k+1 inspect a fresh compatible trio while draining deferred copies.
 * At k+2 and k+3 require two more complete, reject-free observations.
 * An interruption cancels the attempt. Do not restart the counter on a
 * stream of stale copies. The last accepted reference never moves. */
static bool revalidate(D13End *end, const N12Inbox *box, const D13Decision *d,
                       unsigned deferred)
{
    if (!end->gap && !end->remaining) return false;
    if (!continuous(end, box, d, deferred)) {
        end->remaining = 0;
        return false;
    }
    if (end->gap) {
        if (end->bridge == D13_ONE_FRAME) return true;
        end->remaining = 2;
        return false;
    }
    return --end->remaining == 0;
}

bool d13_decide(D13End *end, unsigned frame, const D13Copy *copies,
                unsigned count, D13Decision *d)
{
    if (!end || !d || end->index >= N12_ENDS || frame != end->next ||
        end->bridge > D13_TWO_CLEAN || count > D13_COPIES || (count && !copies)) return false;
    for (unsigned i = 0; i < count; ++i) {
        if (copies[i].lane >= N12_LANES || copies[i].path >= N12_PATHS ||
            (i && copies[i].arrival < copies[i-1].arrival)) return false;
    }
    N12Inbox box;
    if (!n12_open(&box, 1, frame)) return false;
    *d = D13Decision{.selected = M11_NONE};
    end->next++;
    unsigned deferred = receive_batch(end, &box, copies, count, d);
    bool clean = !end->blocked && !d->rejected && !d->generation_change;
    recover(end, &box, d);
    if (revalidate(end, &box, d, deferred)) {
        d->eligible = 7;
        end->blocked = 0;
    }
    end->gap = end->bridge && clean && end->full >= D13_REJOIN &&
               (d->seen || end->bridge == D13_ONE_FRAME) && !(d->seen & (d->seen - 1u));
    box.path_seen[0] &= d->eligible;
    box.path_seen[1] &= d->eligible;
    M11Receipt result;
    if (!n12_decide(&box, &result)) {
        end->holds++;
        end->full = 0;
        return true;
    }
    end->holds = 0;
    d->selected = result.ballot.selected;
    d->votes = result.ballot.votes;
    if (end->bridge && result.ballot.pairs == 3u && !d->rejected && !d->generation_change) {
        if (end->full < D13_REJOIN) end->full++;
        end->last = box.offers[d->selected];
    } else end->full = 0;
    if (result.ballot.pairs == 1u) end->blocked |= d->eligible & ~d->votes;
    if (end->index < F11_STATIONS) {
        double request = result.delivered.thrust[end->index];
        /* Limit relative to this endpoint's actual last latch, even when
         * the sender changes. Holds above never advance a hidden ramp.
         * Apply to all six stations. A receiver has no global fault mask. */
        if (end->limit_step) {
            constexpr double step = static_cast<double>(D13_STEP_N);
            if (request > end->primary + step) request = end->primary + step;
            if (request < end->primary - step) request = end->primary - step;
        }
        end->primary = request;
        end->secondary = result.delivered.tilt[end->index];
    } else end->primary = result.delivered.surface[end->index - F11_STATIONS];
    return true;
}
