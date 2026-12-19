// SPDX-License-Identifier: GPL-3.0-or-later
// 整套指令表决 / Resolve authority, isolation, re-entry and the winning command.
#include "PilotCycle.hpp"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "ProtectionVote.hpp"
#include "Reload.hpp"
#include "tilt_internal.h"

namespace opentriplex::pilot
{
static bool same_task(const Candidate *a, const Candidate *b, bool two_remaining = false)
{
    const unsigned approach = OT_APPROACH_ACTIVE | OT_APPROACH_RESTRICTED | OT_APPROACH_PAUSED;
    const unsigned tangent = OT_TANGENT_ACTIVE | OT_TANGENT_RESTRICTED | OT_TANGENT_PAUSED;
    const unsigned launch =
        OT_LAUNCH_ACTIVE | OT_LAUNCH_ABORT | OT_LAUNCH_ACQUIRED |
        ((a->target.launch.flags & OT_LAUNCH_ABORT) ? 0u : unsigned(OT_LAUNCH_PAUSE));
    return !((a->target.approach.flags ^ b->target.approach.flags) & approach) &&
           !((a->target.tangent.flags ^ b->target.tangent.flags) & tangent) &&
           !((a->target.launch.flags ^ b->target.launch.flags) & launch) &&
           a->target.request.wind_blocked == b->target.request.wind_blocked &&
           same_segment(&a->target, &b->target) && a->guidance.selected == b->guidance.selected &&
           (two_remaining ? f11_same_transfer(&a->action, &b->action)
                          : f11_same_authority(&a->action, &b->action, false)) &&
           fabs(a->target.altitude - b->target.altitude) <= .35 &&
           fabs(a->target.climb - b->target.climb) <= .20 &&
           fabs(a->target.speed - b->target.speed) <= .20;
}
static bool compatible(const Candidate c[3], const M11Offer p[3], unsigned a, unsigned b)
{
    M11Ballot ballot;
    return same_task(c + a, c + b) && f11_same_authority(&c[a].action, &c[b].action, true) &&
           m11_pick(p, (1u << a) | (1u << b), &ballot);
}

static bool choose(const Candidate c[3], const M11Offer p[3], unsigned live, M11Ballot *b)
{
    if (!pair(live))
        return false;
    if (live != 7u) {
        const unsigned first = live & 1u ? 0u : 1u;
        const unsigned second = live & 4u ? 2u : 1u;
        if (!same_task(c + first, c + second, true) || !m11_pick(p, live, b))
            return false;
        const auto preference =
            wing::compare_protection(c[first].action.wing, c[second].action.wing, true);
        if (preference == wing::Preference::Conflict)
            return false;
        if (preference != wing::Preference::Either)
            b->selected = preference == wing::Preference::First ? first : second;
        return true;
    }
    if (live == 7u && same_task(c, c + 1) && same_task(c, c + 2) && same_task(c + 1, c + 2))
        return m11_pick(p, live, b);
    unsigned found = 0;
    for (unsigned a = 0; a < 3; ++a)
        for (unsigned j = a + 1u; j < 3; ++j) {
            const unsigned mask = (1u << a) | (1u << j);
            if ((live & mask) == mask && same_task(c + a, c + j) && m11_pick(p, mask, b))
                ++found;
        }
    // Two different candidate groups must not both claim the same frame.
    return found == 1u;
}

// If one of the last two lanes has enough fresh rotor observations and
// its peer does not, hold the earlier release. Never advance the slower
// counter, borrow its inputs, or turn a failed vote into an authorization.
static bool align_rotor_release(const F11Pilot& pilot, const F11PilotInput& input, unsigned live,
                                F11PilotLane next[3], Candidate c[3], M11Offer offered[3],
                                unsigned& changed)
{
    if (live == 7u || !pair(live))
        return true;
    constexpr unsigned none = 3u;
    unsigned ready = none, waiting = none;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(live & bit))
            continue;
        const auto& t = c[i].target;
        if (t.phase != OT_HOLD || t.request.intent != OT_VERTICAL)
            return true;
        const auto& wing = c[i].action.wing;
        if (wing.reload.flags & OT_RELOAD_RELEASE)
            ready = i;
        if (wing.flags & OT_WAIT_FOR_ROTORS)
            waiting = i;
    }
    if (ready == none || waiting == none)
        return true;
    if (!same_segment(&c[ready].target, &c[waiting].target))
        return false;
    const auto& held = c[waiting].action.wing.reload;
    const auto& prior = pilot.lane[waiting].control.wing;
    const bool staggered = prior.release_deferred && prior.frame + 1u == pilot.next &&
                           (held.flags & OT_RELOAD_REPEAT) &&
                           held.samples == opentriplex::rotor_takeover_samples;
    const auto i = staggered ? waiting : ready;
    next[i].control = pilot.lane[i].control;
    c[i].target.request.defer_release = !staggered;
    c[i].target.request.pair_release = staggered;
    const unsigned reason = staggered ? OT_RELOAD_PAIRED : OT_RELOAD_PEER;
    if (!propose(&pilot, &input.lane[i], &next[i], &c[i], &offered[i], input.thrust_limits) ||
        !(c[i].action.wing.reload.flags & reason))
        return false;
    changed |= 1u << i;
    return true;
}

unsigned Cycle::vote()
{
    quarantine = baseline.quarantine | (7u ^ computed);
    // 前转、返转与保护表决共用几何筛选。The isolated third lane may
    // still compute a proposal, but cannot change a two-lane decision.
    unsigned eligible = computed & geometry_mask & ~quarantine;
    unsigned deferred = 0u;
    if (!align_rotor_release(baseline, input, eligible, next, candidates, proposed, deferred))
        return F11_PILOT_CONSENSUS;
    if (deferred) {
        gate = F11_GATE_TERMINAL;
        realigned |= deferred;
    }
    for (unsigned i = 0; i < 3; ++i) {
        unsigned bit = 1u << i;
        if (!(computed & bit)) {
            next[i] = baseline.lane[i];
            next[i].healthy = 0;
        } else if (quarantine & bit) {
            unsigned a = (i + 1u) % 3u, b = (i + 2u) % 3u;
            bool matched = (geometry_mask & bit) && eligible == (7u ^ bit) &&
                           compatible(candidates, proposed, a, b) &&
                           compatible(candidates, proposed, i, a) &&
                           compatible(candidates, proposed, i, b);
            if (!matched)
                next[i].healthy = 0;
            else if (next[i].healthy >= 19u) {
                quarantine &= ~bit;
                eligible |= bit;
                next[i].healthy = 0;
            } else
                ++next[i].healthy;
        }
    }
    if (!choose(candidates, proposed, eligible, &ballot))
        return F11_PILOT_CONSENSUS;
    if (input.rotor.evidence && !pair(ballot.votes & input.rotor.evidence))
        return F11_PILOT_CONSENSUS;
    if (ballot.pairs == 1u)
        quarantine |= 7u ^ ballot.votes;
    const Candidate *chosen = candidates + ballot.selected;
    limited = chosen->action.limited ? baseline.consecutive_limited + 1u : 0u;
    if (limited > 40u)
        return F11_PILOT_LIMIT;
    unsigned requests = 0;
    for (unsigned i = 0; i < 3; ++i)
        if (ballot.votes & (1u << i))
            if ((candidates[i].action.wing.flags & OT_RETURN_LATCH) ||
                (candidates[i].target.launch.flags & OT_LAUNCH_ABORT))
                requests |= 1u << i;
    if (pair(requests))
        brake = 1u;
    return F11_PILOT_OK;
}
} // namespace opentriplex::pilot
#endif
