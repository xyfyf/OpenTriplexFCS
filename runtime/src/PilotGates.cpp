// SPDX-License-Identifier: GPL-3.0-or-later
// 阶段切换 / Reconcile crossings without sharing a controller or a measurement.
#include "PilotCycle.hpp"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "tilt_internal.h"
#include "MomentGuard.hpp"
#include <string.h>

namespace opentriplex::pilot
{
// 同一帧只认一组几何证据。Use the last issued command for every lane, so
// only measured navigation can exclude a third input. Two overlapping
// pairs are ambiguous and must keep the full voting policy.
static unsigned navigation_mask(const F11Pilot& pilot, const F11PilotInput& input, unsigned paths,
                                M11Offer geometry[3])
{
    for (unsigned i = 0; i < 3; ++i) {
        if (!(paths & (1u << i)))
            continue;
        const auto& m = input.lane[i];
        geometry[i] = {pilot.previous, m.nav, m.density, m.speed};
    }
    M11Ballot ballot{};
    if (paths == 7u && m11_pick(geometry, paths, &ballot) && ballot.pairs == 1u)
        return ballot.votes;
    return 7u;
}

// Only the control calculation sees the latest incidence, load and
// energy protections. A previous good command is not takeover evidence
// for this frame. Recompute a revoked crossing from committed state, so
// neither the PID nor the wing filter integrates this observation twice.
static unsigned check_departure(const F11Pilot& pilot, const F11PilotInput& input,
                                unsigned computed, unsigned live, F11PilotLane next[3],
                                Candidate c[3], M11Offer offer[3], unsigned brake,
                                unsigned& changed)
{
    // A real protection revokes the dwell. A missing second readback
    // only defers its last step, even if a single lane is already ready.
    unsigned blocked = 0, pending = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(computed & bit) || !c[i].target.launch.stable_samples)
            continue;
        const auto& wing = c[i].action.wing;
        if (input.envelope.hold || c[i].action.limited || moment_blocked(c[i].action) ||
            !opentriplex::wing_ready(wing.mode, wing.flags, wing.blend, wing.lateral_blend,
                                     wing.heading_blend))
            blocked |= bit;
        else if (c[i].target.request.await_readback_pair &&
                 (c[i].target.launch.flags & OT_LAUNCH_ACQUIRED))
            pending |= bit;
    }
    if (!blocked && !pending)
        return computed;
    const bool wait = live != 7u && pair(live) && (blocked & live);
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        const bool local = blocked & bit;
        auto& launch = c[i].target.launch;
        if (!(computed & bit) || (!local && !(pending & bit) && !(wait && (live & bit))))
            continue;
        if (!(launch.flags & OT_LAUNCH_ACQUIRED)) {
            if (local) {
                launch.flags |= OT_LAUNCH_GUARD;
                launch.stable_samples = next[i].route.launch.stable_samples = 0;
            }
            continue;
        }
        auto lane = pilot.lane[i];
        Candidate replacement{};
        const auto rule = local ? LaunchConstraint::Guard : LaunchConstraint::Wait;
        if (!prepare_route(&pilot, &input.lane[i], &lane, &replacement.target, brake, input, i,
                           wing::ApproachCrossing::Local, rule)) {
            computed &= ~bit;
            continue;
        }
        require_readbacks(replacement.target.request,
                          live & (~input.reused_feedback | carry(pilot, input)));
        if (replacement.target.phase != OT_DEPART || !guide(pilot, input, i, lane, replacement) ||
            !propose(&pilot, &input.lane[i], &lane, &replacement, &offer[i], input.thrust_limits)) {
            computed &= ~bit;
            continue;
        }
        next[i] = lane;
        c[i] = replacement;
        changed |= bit;
    }
    return computed;
}

// A crossing decision based on height, lift, lag or ground speed must
// never be re-run at a substituted geographic midpoint. Only the more
// restrictive outcome may be shared, and only by two compatible lanes.
static unsigned align_departure(const F11Pilot& pilot, const F11PilotInput& input, unsigned live,
                                F11PilotLane next[3], Candidate c[3], unsigned brake,
                                unsigned& changed)
{
    unsigned abort = 0, pause = 0, released = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(live & bit))
            continue;
        const unsigned flags = c[i].target.launch.flags;
        if (!(flags & OT_LAUNCH_ACTIVE))
            return F11_GATE_LOCAL;
        if (flags & OT_LAUNCH_ABORT)
            abort |= bit;
        else if (flags & OT_LAUNCH_PAUSE)
            pause |= bit;
        else if (flags & OT_LAUNCH_ACQUIRED)
            released |= bit;
    }
    // With a full set the independent votes choose the majority. A
    // single suspect lane may neither launch nor abort its peers.
    if (live == 7u)
        return F11_GATE_LOCAL;
    const auto rule = abort   ? LaunchConstraint::Abort
                      : pause ? LaunchConstraint::Pause
                              : LaunchConstraint::Wait;
    const unsigned repeat = abort              ? live & ~abort
                            : pause            ? live & ~pause
                            : released != live ? released
                                               : 0u;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(repeat & bit))
            continue;
        auto lane = pilot.lane[i];
        OtSetpoint target{};
        if (!prepare_route(&pilot, &input.lane[i], &lane, &target, brake, input, i,
                           wing::ApproachCrossing::Local, rule))
            continue;
        next[i] = lane;
        c[i].target = target;
        changed |= bit;
    }
    return changed ? F11_GATE_DEPARTURE : F11_GATE_LOCAL;
}

// Position alone cannot reconcile a split when the stopping distance
// also depends on measured speed. Keep all observations lane-local.
// Two compatible channels start at the earlier gate and wait for both
// to finish. With three, an outlier cannot force entry or release.
static unsigned align_terminal(const F11Pilot& pilot, const F11PilotInput& input, unsigned live,
                               F11PilotLane next[3], Candidate c[3], unsigned brake,
                               unsigned& changed)
{
    unsigned braking = 0, holding = 0, restricted = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(live & bit))
            continue;
        const auto& target = c[i].target;
        if (!(target.approach.flags & OT_APPROACH_MONITORING) ||
            target.leg + 1u != pilot.plan.count)
            return F11_GATE_LOCAL;
        if (target.approach.flags & OT_APPROACH_ACTIVE)
            braking |= bit;
        if (target.phase == OT_HOLD)
            holding |= bit;
        if (target.approach.flags & OT_APPROACH_RESTRICTED)
            restricted |= bit;
    }
    const bool begin = braking && braking != live && (live != 7u || pair(braking));
    const bool wait = braking == live && holding && holding != live && !pair(holding);
    const unsigned replay = begin ? live & ~braking : wait ? holding : 0u;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(replay & bit))
            continue;
        auto revised = pilot.lane[i];
        OtSetpoint target{};
        const auto rule =
            begin ? wing::ApproachCrossing::BeginBraking : wing::ApproachCrossing::WaitForStop;
        if (!prepare_route(&pilot, &input.lane[i], &revised, &target, brake, input, i, rule) ||
            target.phase != OT_BRAKE || !(target.approach.flags & OT_APPROACH_ACTIVE))
            continue;
        next[i] = revised;
        c[i].target = target;
        changed |= bit;
        if (target.approach.flags & OT_APPROACH_RESTRICTED)
            restricted |= bit;
    }
    // A single remaining pair must not consume wing lift faster than
    // either lane permits. Re-run from the original cursor so braking
    // and its jerk budget advance exactly once.
    if (live != 7u) {
        unsigned paused = 0;
        for (unsigned i = 0; i < 3; ++i)
            if ((live & (1u << i)) && (c[i].target.approach.flags & OT_APPROACH_PAUSED))
                paused |= 1u << i;
        for (unsigned i = 0; paused && i < 3; ++i) {
            const unsigned bit = 1u << i;
            if (!(live & bit) || (paused & bit))
                continue;
            auto revised = pilot.lane[i];
            OtSetpoint target{};
            const auto rule = begin && !(braking & bit) ? wing::ApproachCrossing::BeginBraking
                                                        : wing::ApproachCrossing::WaitForStop;
            if (!prepare_route(&pilot, &input.lane[i], &revised, &target, brake, input, i, rule,
                               LaunchConstraint::Local, true) ||
                !(target.approach.flags & OT_APPROACH_PEER_PAUSE))
                continue;
            next[i] = revised;
            c[i].target = target;
            changed |= bit;
            if (target.approach.flags & OT_APPROACH_RESTRICTED)
                restricted |= bit;
        }
    }
    // A restriction can only remove descent authority. Two compatible
    // lanes may latch the stricter result, never vote it away.
    if (live != 7u && restricted) {
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned bit = 1u << i;
            if ((live & bit) && !(restricted & bit) && next[i].route.approach.active) {
                next[i].route.approach.restricted = 1;
                c[i].target.approach.flags |= OT_APPROACH_RESTRICTED;
                changed |= bit;
            }
        }
    }
    return changed ? F11_GATE_TERMINAL : F11_GATE_LOCAL;
}

// A tangent return has no distance-based approach report. Crossing its
// speed gate cannot be decided by moving either navigation position.
static unsigned align_tangent_stop(const F11Pilot& pilot, const F11PilotInput& input, unsigned live,
                                   F11PilotLane next[3], Candidate c[3], unsigned brake,
                                   unsigned& changed)
{
    unsigned holding = 0, paused = 0, restricted = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(live & bit))
            continue;
        const auto& t = c[i].target;
        if (t.phase < OT_BRAKE || t.approach.flags || !(t.tangent.flags & OT_TANGENT_ACTIVE))
            return F11_GATE_LOCAL;
        if (t.phase == OT_HOLD)
            holding |= bit;
        if (t.tangent.flags & OT_TANGENT_PAUSED)
            paused |= bit;
        if (t.tangent.flags & OT_TANGENT_RESTRICTED)
            restricted |= bit;
    }
    const unsigned defer_hold = !pair(holding) ? holding : 0u;
    const unsigned defer_brake = live != 7u && paused ? live & ~paused : 0u;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!((defer_hold | defer_brake) & bit))
            continue;
        auto revised = pilot.lane[i];
        OtSetpoint target{};
        const auto rule = (defer_hold & bit) ? wing::ApproachCrossing::WaitForStop
                                             : wing::ApproachCrossing::Local;
        if (!prepare_route(&pilot, &input.lane[i], &revised, &target, brake, input, i, rule,
                           LaunchConstraint::Local, (defer_brake & bit) != 0u) ||
            target.phase != OT_BRAKE || !(target.tangent.flags & OT_TANGENT_ACTIVE))
            continue;
        next[i] = revised;
        c[i].target = target;
        changed |= bit;
        if (target.tangent.flags & OT_TANGENT_RESTRICTED)
            restricted |= bit;
    }
    if (live != 7u && restricted) {
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned bit = 1u << i;
            if (!(live & bit) || (restricted & bit))
                continue;
            next[i].route.tangent.restricted = 1u;
            c[i].target.tangent.flags |= OT_TANGENT_RESTRICTED;
            changed |= bit;
        }
    }
    return changed ? F11_GATE_TERMINAL : F11_GATE_LOCAL;
}

/* With offsets inside the position tolerance, one lane can reach a
 * waypoint or the start of braking one frame before its peers. Select
 * the majority's crossing decision. Keep progress, height, turn preview
 * and remaining distance tied to each lane's own navigation estimate. */
static unsigned align_gate(const F11Pilot *s, const F11PilotInput *in, unsigned paths,
                           unsigned live, const M11Offer geometry[3], F11PilotLane next[3],
                           Candidate c[3], unsigned brake, unsigned *changed)
{
    *changed = 0;
    if (!pair(live))
        return F11_GATE_LOCAL;
    M11Ballot b;
    if (s->plan.launch.max_lead_mps > 0.) {
        for (unsigned i = 0; i < 3; ++i)
            if ((live & (1u << i)) && c[i].target.launch.flags) {
                if (!m11_pick(geometry, live, &b) || b.votes != live)
                    return F11_GATE_LOCAL;
                return align_departure(*s, *in, live, next, c, brake, *changed);
            }
    }
    if (m11_pick(geometry, live, &b) && b.votes == live) {
        bool terminal = true;
        for (unsigned i = 0; i < 3; ++i)
            if ((live & (1u << i)) && !(c[i].target.approach.flags & OT_APPROACH_MONITORING))
                terminal = false;
        if (terminal)
            return align_terminal(*s, *in, live, next, c, brake, *changed);
        if (align_tangent_stop(*s, *in, live, next, c, brake, *changed) == F11_GATE_TERMINAL)
            return F11_GATE_TERMINAL;
    }
    unsigned common = 0;
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = i + 1u; j < 3; ++j) {
            unsigned both = (1u << i) | (1u << j);
            if ((live & both) == both && same_segment(&c[i].target, &c[j].target) &&
                m11_pick(geometry, both, &b))
                common |= both;
        }
    if (common == 7u && paths == live)
        return F11_GATE_LOCAL;
    /* A 1:1 split has no majority. Only for two mutually compatible
     * positions use the geometric midpoint for the crossing test. The
     * midpoint never substitutes for either lane's navigation estimate. */
    if (!common && live == 7u)
        return F11_GATE_LOCAL;
    if (!m11_pick(geometry, common ? common : live, &b))
        return F11_GATE_LOCAL;
    unsigned anchor = b.selected;
    double gate[2] = {in->lane[anchor].nav.p[0], in->lane[anchor].nav.p[1]};
    if (!common) {
        for (unsigned i = 0; i < 3; ++i)
            if (i != anchor && (live & (1u << i)))
                for (unsigned j = 0; j < 2; ++j)
                    gate[j] = .5 * (gate[j] + in->lane[i].nav.p[j]);
    }
    for (unsigned i = 0; i < 3; ++i)
        if ((paths & (1u << i)) && (!common || !same_segment(&c[i].target, &c[anchor].target))) {
            if (i != anchor && !m11_pick(geometry, (1u << i) | (1u << anchor), &b))
                continue;
            F11PilotLane revised = s->lane[i];
            F11Sense local = in->lane[i];
            local.nav.p[0] = gate[0];
            local.nav.p[1] = gate[1];
            OtSetpoint target;
            if (!prepare_route(s, &local, &revised, &target, brake, *in, i) ||
                (common && !same_segment(&target, &c[anchor].target)))
                continue;
            // 只保留过线决定。中点生成的速度、剩余距离和停点全部丢弃。
            if (same_segment(&target, &c[i].target)) {
                *changed |= 1u << i;
                continue;
            }
            wing::ApproachCrossing rule{};
            if (target.leg != c[i].target.leg)
                rule = target.leg > c[i].target.leg ? wing::ApproachCrossing::BeginLeg
                                                    : wing::ApproachCrossing::WaitForLeg;
            else if (!brake && s->plan.loiter_radius == 0. &&
                     s->plan.approach.deceleration_mps2 == 0. && !s->lane[i].route.tangent.active &&
                     target.leg + 1u == s->plan.count &&
                     (target.tangent.flags || c[i].target.tangent.flags))
                rule = target.tangent.flags ? wing::ApproachCrossing::BeginBraking
                                            : wing::ApproachCrossing::WaitForBrake;
            else
                continue;
            auto measured = s->lane[i];
            OtSetpoint confirmed{};
            if (!prepare_route(s, &in->lane[i], &measured, &confirmed, brake, *in, i, rule) ||
                !same_segment(&confirmed, &target))
                continue;
            next[i] = measured;
            c[i].target = confirmed;
            *changed |= 1u << i;
        }
    return !*changed ? F11_GATE_LOCAL : common ? F11_GATE_PAIR : F11_GATE_MIDPOINT;
}

unsigned Cycle::compute()
{
    M11Offer geometry[3]{};
    geometry_mask = navigation_mask(baseline, input, paths, geometry);
    const unsigned eligible = geometry_mask & ~baseline.quarantine;
    // Preserve pre-alignment cursors. A lane whose subsequent control
    // calculation fails must not decide a waypoint or a brake crossing.
    F11PilotLane local[3];
    memcpy(local, next, sizeof local);
    OtSetpoint original[3] = {};
    for (unsigned i = 0; i < 3; ++i)
        original[i] = candidates[i].target;
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        gate = align_gate(&baseline, &input, paths, paths & eligible, geometry, next, candidates,
                          brake, &realigned);
        computed = 0;
        // Exclude isolated and incompatible observations before calculating
        // authority. A failed lane is removed on the second attempt as well.
        const unsigned fresh = paths & eligible & (~input.reused_feedback | carry(baseline, input));
        for (unsigned i = 0; i < 3; ++i)
            if (paths & (1u << i)) {
                require_readbacks(candidates[i].target.request, fresh);
                if (baseline.quarantine & (1u << i))
                    f11_reacquire(&next[i].control, candidates[i].target.request.intent,
                                  input.frame);
                if (guide(baseline, input, i, next[i], candidates[i]) &&
                    propose(&baseline, input.lane + i, next + i, candidates + i, proposed + i,
                            input.thrust_limits))
                    computed |= 1u << i;
            }
        if (baseline.plan.launch.max_lead_mps > 0. && (computed == paths || attempt)) {
            unsigned revised = 0;
            computed = check_departure(baseline, input, computed, computed & eligible, next,
                                       candidates, proposed, brake, revised);
            if (revised) {
                gate = F11_GATE_DEPARTURE;
                realigned |= revised;
            }
        }
        if (!pair(computed))
            return F11_PILOT_CONTROL;
        if (computed == paths || attempt)
            break;
        paths = computed;
        memcpy(next, local, sizeof next);
        for (unsigned i = 0; i < 3; ++i)
            candidates[i].target = original[i];
    }
    return F11_PILOT_OK;
}
} // namespace opentriplex::pilot
#endif
