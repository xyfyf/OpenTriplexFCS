// SPDX-License-Identifier: GPL-3.0-or-later
// 整套指令表决 / Resolve authority, isolation, re-entry and the winning command.
#include "PilotCycle.hpp"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "ProtectionVote.hpp"
#include "VectorDirector.hpp"
#include "CommandFeedback.hpp"
#include "Reload.hpp"
#include "tilt_internal.h"

namespace opentriplex::pilot
{
static wing::TurnReference speed_reference(const Candidate& lane)
{
    return {lane.target, lane.guidance};
}

static bool supported_except_moments(const Candidate& proposal, const Candidate& supporter)
{
    // A qualifying dwell must survive the actual ballot. A later check
    // on the selected lane alone would miss a peer's torque shortfall.
    if (((supporter.action.wing.reload.flags & OT_RELOAD_RELEASE) ||
         (supporter.target.launch.flags & OT_LAUNCH_ACQUIRED)) &&
        (!supporter.observation ||
         !permits_handover(*supporter.observation, supporter.action, proposal.action.command)))
        return false;
    const auto& r = supporter.action.thrust_vector;
    if (r.flags) {
        const auto& wing = supporter.action.wing;
        const double step = wing.tilt_rate * F11_DT;
        const double ceiling = fmax(wing.tilt_ceiling, r.previous_tilt_rad - step);
        if (!supporter.observation || proposal.action.command.tilt[0] > ceiling + 1.e-12 ||
            !supports_vector(*supporter.observation, r, proposal.action.command))
            return false;
    }
    return wing::respects_guards(proposal.action.wing, supporter.action.wing) &&
           wing::respects_turn(speed_reference(proposal), speed_reference(supporter));
}

static bool supported_by(const Candidate& proposal, const Candidate& supporter)
{
    return supported_except_moments(proposal, supporter) && supports_moments(proposal, supporter);
}

// Two readbacks can straddle the configured support floor while both
// lanes are moving back or holding still. This exception never starts a return,
// qualifies a new wing mode or releases a hover dwell.
static bool compatible_return(const Candidate& a, const Candidate& b)
{
    const auto& x = a.action.wing;
    const auto& y = b.action.wing;
    const auto& first = a.action.thrust_vector;
    const auto& second = b.action.thrust_vector;
    const auto inbound = [](const OtVectorReport& r) {
        return (r.flags & OT_VECTOR_ACTIVE) && !(r.flags & OT_VECTOR_HELD) &&
               r.proposed_tilt_rad <= r.previous_tilt_rad &&
               r.allowed_tilt_rad == r.proposed_tilt_rad;
    };
    // SPLIT and TOTAL explain each lane's local deficit. The other
    // lane's actual command is checked on this measurement in select_pair.
    constexpr unsigned dwell = OT_RELOAD_COMMAND_LIMIT | OT_RELOAD_REPEAT | OT_RELOAD_PEER;
    const bool reversing =
        (x.mode == OT_RELOAD || x.mode == OT_DECELERATE) && (x.flags & y.flags & OT_RETURN_LATCH);
    const auto stationary = [](const Candidate& c) {
        return c.target.phase == OT_HOLD && c.target.request.intent == OT_VERTICAL &&
               c.target.speed == 0. && c.target.climb == 0. && c.action.wing.mode == OT_ROTOR &&
               c.action.wing.blend == 0. && !c.action.wing.reload.flags &&
               !(c.action.wing.flags & OT_RETURN_LATCH);
    };
    return a.target.phase >= OT_BRAKE && a.target.request.intent == b.target.request.intent &&
           (a.target.request.intent == OT_INBOUND || a.target.request.intent == OT_VERTICAL) &&
           x.mode == y.mode && (reversing || (stationary(a) && stationary(b))) &&
           !((x.flags | y.flags) & OT_NO_AUTHORITY) && ((x.flags ^ y.flags) & OT_ROTOR_SHORTFALL) &&
           x.rotor.can_support && y.rotor.can_support &&
           x.flow.history.held == y.flow.history.held && x.flow.limiting == y.flow.limiting &&
           !((x.reload.flags ^ y.reload.flags) & ~dwell) &&
           !((x.reload.flags | y.reload.flags) & OT_RELOAD_RELEASE) && inbound(first) &&
           inbound(second) && !((first.flags ^ second.flags) & OT_VECTOR_SHORT) &&
           first.floor_fraction == second.floor_fraction;
}

static bool same_task(const OtPlan& plan, const Candidate *a, const Candidate *b,
                      bool two_remaining = false)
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
           a->target.request.min_projected_support == b->target.request.min_projected_support &&
           (two_remaining || !((a->action.wing.flags ^ b->action.wing.flags) & OT_VECTOR_LIMIT)) &&
           same_segment(&a->target, &b->target) && a->guidance.selected == b->guidance.selected &&
           (f11_same_transfer(&a->action, &b->action) ||
            (two_remaining && compatible_return(*a, *b))) &&
           wing::compatible_turns(plan, speed_reference(*a), speed_reference(*b), two_remaining) &&
           wing::compatible_guards(a->action.wing, b->action.wing, two_remaining) &&
           fabs(a->target.altitude - b->target.altitude) <= .35 &&
           fabs(a->target.climb - b->target.climb) <= .20 &&
           fabs(a->target.speed - b->target.speed) <= .20;
}

// A pending dwell is not a release. Prefer preserving both observations
// when protection is otherwise indifferent. If neither proposal can do
// that, keep flying the selected vector and cancel only the lost dwell.
static bool retains_sample(const Candidate& proposal, const Candidate& supporter)
{
    return (!supporter.target.launch.stable_samples && !supporter.action.wing.reload.samples) ||
           (supporter.observation && moment_clearance(proposal, supporter) &&
            permits_handover(*supporter.observation, supporter.action, proposal.action.command));
}

// 一对支持者 / Use the same final check for a degraded pair and for
// the sole pair left after checking all three complete proposals.
static bool select_pair(const Candidate c[3], M11Ballot& ballot)
{
    const unsigned first = ballot.votes & 1u ? 0u : 1u;
    const unsigned second = ballot.votes & 4u ? 2u : 1u;
    const bool first_allowed = supported_by(c[first], c[second]);
    const bool second_allowed = supported_by(c[second], c[first]);
    if (compatible_return(c[first], c[second])) {
        // Keep the whole conservative proposal, including its readback.
        // A real force or steering conflict still vetoes this choice.
        const bool low_first = c[first].action.wing.flags & OT_ROTOR_SHORTFALL;
        ballot.selected = low_first ? first : second;
        return low_first ? first_allowed : second_allowed;
    }
    if (!first_allowed && !second_allowed)
        return false;
    if (first_allowed != second_allowed) {
        ballot.selected = first_allowed ? first : second;
        return true;
    }
    const auto preference =
        wing::compare_protection(c[first].action.wing, c[second].action.wing, true);
    if (preference == wing::Preference::Conflict)
        return false;
    if (preference != wing::Preference::Either)
        ballot.selected = preference == wing::Preference::First ? first : second;
    else {
        const bool keep_first = retains_sample(c[first], c[second]);
        const bool keep_second = retains_sample(c[second], c[first]);
        if (keep_first != keep_second)
            ballot.selected = keep_first ? first : second;
        else if (c[first].target.request.carried_feedback ||
                 c[second].target.request.carried_feedback)
            ballot.selected = c[first].target.request.carried_feedback ? second : first;
    }
    return true;
}

// 三路保护交集 / The medoid remains the first choice. If it violates
// any supporter's hard limit, only another complete and independently
// allocated command can replace it. No axis is spliced or reallocated.
static bool select_group(const Candidate c[3], M11Ballot& ballot)
{
    if (ballot.pairs == 1u)
        return select_pair(c, ballot);
    const auto admissible = [&](unsigned lane) {
        for (unsigned i = 0; i < 3; ++i)
            if (!supported_by(c[lane], c[i]))
                return false;
        return true;
    };
    // When the physical commands coincide the medoid can be an old
    // observation. Prefer a complete fresh solution from a supporting pair.
    // Keep the common vertex of two overlapping pairs unchanged.
    const auto& request = c[ballot.selected].target.request;
    if (ballot.pairs == 3u && request.repeated_feedback &&
        (request.intent == OT_OUTBOUND || request.intent == OT_CRUISE)) {
        unsigned fresh = 0u;
        for (unsigned i = 0; i < 3; ++i)
            if (!c[i].target.request.repeated_feedback)
                fresh |= 1u << i;
        if (pair(fresh))
            for (unsigned i = 0; i < 3; ++i)
                if ((fresh & (1u << i)) && admissible(i)) {
                    ballot.selected = i;
                    return true;
                }
    }
    if (admissible(ballot.selected))
        return true;
    // With overlapping pairs the common vertex is the only proposal
    // that agrees with both neighbours in physical command space.
    if (ballot.pairs != 3u)
        return false;
    for (unsigned i = 0; i < 3; ++i)
        if (i != ballot.selected && admissible(i)) {
            ballot.selected = i;
            return true;
        }
    return false;
}

// 重入要求整组有解。Three different winners of the three pair votes
// can form a cycle. A returning lane must not interrupt a working pair
// on its twentieth sample just because each pair separately has a winner.
static bool reentry_group(const OtPlan& plan, const Candidate c[3], const M11Offer p[3])
{
    M11Ballot trial{};
    if (!m11_pick(p, 7u, &trial) || trial.pairs != 3u)
        return false;
    for (unsigned i = 0; i < 3u; ++i) {
        const unsigned j = (i + 1u) % 3u;
        if (!same_task(plan, c + i, c + j) ||
            !f11_same_authority(&c[i].action, &c[j].action, true) ||
            !(supported_by(c[i], c[j]) || supported_by(c[j], c[i])))
            return false;
    }
    return select_group(c, trial);
}

static bool choose(const OtPlan& plan, const Candidate c[3], const M11Offer p[3], unsigned live,
                   M11Ballot *b)
{
    if (!pair(live))
        return false;
    if (live != 7u) {
        const unsigned first = live & 1u ? 0u : 1u;
        const unsigned second = live & 4u ? 2u : 1u;
        return same_task(plan, c + first, c + second, true) && m11_pick(p, live, b) &&
               select_pair(c, *b);
    }
    if (same_task(plan, c, c + 1) && same_task(plan, c, c + 2) && same_task(plan, c + 1, c + 2)) {
        if (!m11_pick(p, live, b))
            return false;
        if (select_group(c, *b))
            return true;
        if (b->pairs != 3u)
            return false;
        // The three measurements agree, but the constraints do not.
        // Retain a unique pair only if neither of the two other pairs
        // can supply a whole solution. Two groups remain ambiguous.
    }
    unsigned found = 0;
    for (unsigned a = 0; a < 3; ++a)
        for (unsigned j = a + 1u; j < 3; ++j) {
            const unsigned mask = (1u << a) | (1u << j);
            M11Ballot pair_vote{};
            if (same_task(plan, c + a, c + j) && m11_pick(p, mask, &pair_vote) &&
                select_pair(c, pair_vote)) {
                *b = pair_vote;
                ++found;
            }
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

// 两路都可独立交接，互相执行对方指令却会超限。Only a common
// crossing with physically compatible offers may be held here. Never
// try to cure a missing measurement or unrelated disagreement by replay.
static bool defer_crossing(Cycle& frame, unsigned live)
{
    M11Ballot geometry{};
    if (!pair(live) || !m11_pick(frame.proposed, live, &geometry) || geometry.votes != live ||
        geometry.pairs != (live == 7u ? 3u : 1u))
        return false;
    const auto& pilot = frame.baseline;
    const auto& input = frame.input;
    const auto& c = frame.candidates;
    const bool outbound = c[geometry.selected].target.launch.flags & OT_LAUNCH_ACQUIRED;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(live & (1u << i)))
            continue;
        // A carried rotor observation cannot be deferred a second time.
        const auto& reload = c[i].action.wing.reload;
        if (outbound ? !(c[i].target.launch.flags & OT_LAUNCH_ACQUIRED)
                     : !(reload.flags & OT_RELOAD_RELEASE) ||
                           (reload.flags & (OT_RELOAD_PAIRED | OT_RELOAD_REPEAT)))
            return false;
        bool all = true;
        for (unsigned j = 0; j < 3u; ++j) {
            if (!(live & (1u << j)) || i == j)
                continue;
            if (!same_task(pilot.plan, &c[i], &c[j], live != 7u))
                return false;
            all &= permits_handover(input.lane[j], c[j].action, c[i].action.command) &&
                   moment_clearance(c[i], c[j]);
        }
        if (all)
            return false; // the failed ballot has another cause
    }

    // Exactly one retry. Recreate the route or just the final rotor
    // step from committed history. No candidate has been issued yet.
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(live & (1u << i)))
            continue;
        auto& lane = frame.next[i];
        auto& staged = frame.candidates[i];
        const auto& sample = input.lane[i];
        if (outbound) {
            lane = pilot.lane[i];
            staged = {};
            if (!prepare_route(&pilot, &sample, &lane, &staged.target, frame.brake, input, i,
                               wing::ApproachCrossing::Local, LaunchConstraint::Guard))
                return false;
            require_readbacks(staged.target.request,
                              live & (~input.reused_feedback | carry(pilot, input)));
            if (staged.target.phase != OT_DEPART ||
                !(staged.target.launch.flags & OT_LAUNCH_GUARD) ||
                !guide(pilot, input, i, lane, staged))
                return false;
        } else {
            lane.control = pilot.lane[i].control;
            staged.target.request.defer_release = 1u;
        }
        if (!propose(&pilot, &sample, &lane, &staged, &frame.proposed[i], input.thrust_limits) ||
            (!outbound && !(staged.action.wing.reload.flags & OT_RELOAD_PEER)))
            return false;
    }
    frame.gate = outbound ? F11_GATE_DEPARTURE : F11_GATE_TERMINAL;
    frame.realigned |= live;
    return true;
}

// A single third lane must not be able to impose a hold on a working
// pair. Try this only after the normal full-group and unique-pair votes
// have failed. No arbitrary geometry, route or power disagreement can
// be healed by asking for less wing authority.
static bool defer_moment_transfer(Cycle& frame, unsigned live)
{
    M11Ballot geometry{};
    const auto& pilot = frame.baseline;
    const auto& c = frame.candidates;
    if (!pair(live) || (live & pilot.quarantine) || pilot.plan.moment_floor.roll_nm == 0. ||
        !m11_pick(frame.proposed, live, &geometry) || geometry.votes != live ||
        geometry.pairs != (live == 7u ? 3u : 1u))
        return false;

    unsigned retry = 0u;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(live & (1u << i)))
            continue;
        const auto intent = c[i].target.request.intent;
        if ((intent != OT_CRUISE && intent != OT_OUTBOUND) ||
            (c[i].action.wing.flags & OT_RETURN_LATCH) ||
            (c[i].target.launch.flags & OT_LAUNCH_ACQUIRED))
            return false;
        if (!c[i].action.moment_hold)
            retry |= 1u << i;
        bool can_issue = true;
        for (unsigned j = 0; j < 3u; ++j) {
            if (!(live & (1u << j)) || i == j)
                continue;
            if (!same_task(pilot.plan, &c[i], &c[j], live != 7u) ||
                !supported_except_moments(c[i], c[j]))
                return false;
            can_issue &= supports_moments(c[i], c[j]);
        }
        if (can_issue)
            return false;
    }
    if (!retry)
        return false;

    for (unsigned i = 0; i < 3u; ++i) {
        if (!(retry & (1u << i)))
            continue;
        auto& staged = frame.candidates[i];
        auto& lane = frame.next[i];
        lane.control = pilot.lane[i].control;
        if (!propose(&pilot, &frame.input.lane[i], &lane, &staged, &frame.proposed[i],
                     frame.input.thrust_limits, true) ||
            !staged.action.moment_hold)
            return false;
        if (staged.target.launch.stable_samples) {
            staged.target.launch.flags |= OT_LAUNCH_GUARD;
            staged.target.launch.stable_samples = lane.route.launch.stable_samples = 0u;
        }
    }
    frame.gate = F11_GATE_MOMENTS;
    frame.realigned |= retry;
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
            bool matched = (geometry_mask & bit) && eligible == (7u ^ bit) &&
                           reentry_group(baseline.plan, candidates, proposed);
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
    if (!choose(baseline.plan, candidates, proposed, eligible, &ballot)) {
        bool crossing = false;
        for (unsigned i = 0; i < 3u; ++i)
            if (eligible & (1u << i))
                crossing |= (candidates[i].target.launch.flags & OT_LAUNCH_ACQUIRED) ||
                            (candidates[i].action.wing.reload.flags & OT_RELOAD_RELEASE);
        if (crossing ? !defer_crossing(*this, eligible) : !defer_moment_transfer(*this, eligible))
            return F11_PILOT_CONSENSUS;
        if (!choose(baseline.plan, candidates, proposed, eligible, &ballot))
            return F11_PILOT_CONSENSUS;
    }
    if (input.rotor.evidence && !pair(ballot.votes & input.rotor.evidence))
        return F11_PILOT_CONSENSUS;
    if (ballot.pairs == 1u)
        quarantine |= 7u ^ ballot.votes;
    const Candidate *chosen = candidates + ballot.selected;
    // The final vote may be narrower than the pre-allocation geometry.
    // A new timestamp on a dissenting lane cannot authorize this pair.
    const auto& request = chosen->target.request;
    if (request.intent == OT_CRUISE || request.intent == OT_OUTBOUND) {
        const unsigned fresh = ballot.votes & ~input.reused_feedback;
        const auto& prior = baseline.lane[baseline.last_selected].control.wing;
        const auto& action = chosen->action;
        const unsigned carried = ballot.votes == baseline.last_votes ? carry(baseline, input) : 0u;
        if (!pair(fresh | carried) || request.repeated_feedback || input.envelope.hold) {
            if (advances_transfer(prior, action.wing, baseline.previous.tilt[0],
                                  action.command.tilt[0]) ||
                (chosen->target.launch.flags & OT_LAUNCH_ACQUIRED))
                return F11_PILOT_CONSENSUS;
            for (unsigned axis = 0; axis < 3u; ++axis)
                if (action.rates.schedule.issued.weight[axis] > baseline.rate_history.weight[axis])
                    return F11_PILOT_CONSENSUS;
        }
    }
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
