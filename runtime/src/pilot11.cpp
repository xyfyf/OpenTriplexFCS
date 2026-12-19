/* SPDX-License-Identifier: GPL-3.0-or-later
 * Three independent cursors, energy states, rate loops and allocations.
 * Only a complete checked proposal is selected, never a per-axis median. */
#include "pilot11.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "vote11.h"
#include "ThrustBounds.hpp"
#include "Departure.hpp"
#include "ProtectionVote.hpp"
#include "wing_internal.h"
#include "tilt_internal.h"
#include <string.h>

using opentriplex::LaunchConstraint;

typedef struct {
    OtSetpoint target;
    F11Action action;
    OtModeReport guidance;
} Candidate;

unsigned f11_pilot_init(F11Pilot *state, const OtRoute *route, const F11Actuators *previous,
                        uint32_t initial_frame)
{
    if (!state || !route || !f11_bounds(previous))
        return OT_PLAN_INPUT;
    OtPlan plan;
    unsigned result = ot_plan(route, &plan);
    if (result != OT_PLAN_OK)
        return result;
    for (unsigned j = 0; j < 6; ++j) {
        if (fabs(previous->tilt[j] - previous->tilt[0]) > 1.e-9)
            return OT_PLAN_INPUT;
        if (plan.entry == OT_FROM_HOVER ? previous->tilt[j] > .05 : previous->tilt[j] < 1.46)
            return OT_PLAN_INPUT;
    }
    const F11Actuators last = *previous;
    memset(state, 0, sizeof *state);
    state->plan = plan;
    state->previous = last;
    state->next = initial_frame;
    state->active = 1u;
    return OT_PLAN_OK;
}

static bool pair(unsigned mask)
{
    return mask == 3u || mask == 5u || mask == 6u || mask == 7u;
}
static bool usable(const F11Sense *m)
{
    /* The route follower has no reconfiguration authority for a failed
     * airframe. Do not run this nominal API through actuator faults. */
    if (m->unavailable || m->jammed || m->locked_surface || m->supply_lost ||
        m->inhibit_unloading || m->measured_vertical_load || m->synchronize || m->retain ||
        m->layout > 1u || !f11_bounds(&m->feedback) || !valid(m->density, .7, 1.5) ||
        !valid(m->mass, 1600., 3000.) || !valid(m->speed, 0., 100.) ||
        !valid(m->wing_fraction, -1., 2.) || !valid(m->winding, 0., .70))
        return false;
    double relative[3], body[3], norm = 0.;
    for (unsigned i = 0; i < 4; ++i) {
        if (!valid(m->nav.q[i], -1.001, 1.001))
            return false;
        norm += m->nav.q[i] * m->nav.q[i];
    }
    if (!valid(norm, .9999, 1.0001))
        return false;
    for (unsigned i = 0; i < 3; ++i) {
        if (!valid(m->wind[i], -30., 30.) || !valid(m->nav.v[i], -100., 100.) ||
            !valid(m->nav.p[i], -5000., i == 0 ? 10000. : 5000.) ||
            !valid(m->nav.omega[i], -2., 2.) || !valid(m->cg[i], -.35, .35))
            return false;
        relative[i] = m->nav.v[i] - m->wind[i];
    }
    rotate11(m->nav.q, relative, true, body);
    double reference = fmax(0., body[0]);
    return fabs(m->speed - reference) <= 2.5 + .035 * reference;
}

// A long absence invalidates the route cursor. Reconstruct only the
// phase, leg and ramp time agreed by two active peers. Body state, trim,
// integrators and navigation are never taken from another lane.
static bool synchronize_cursor(const F11Pilot& pilot, const F11PilotInput& samples, unsigned lane,
                               F11PilotLane& shadow)
{
    const auto& old = shadow.control.wing;
    if (pilot.quarantine != (1u << lane) || pilot.brake || samples.brake || old.protection ||
        old.returning || old.timed_out)
        return false;
    const auto& first = pilot.lane[(lane + 1u) % 3u];
    const auto& second = pilot.lane[(lane + 2u) % 3u];
    const auto& a = first.route;
    const auto& b = second.route;
    if (!a.started || !b.started || a.frame != pilot.next - 1u || b.frame != a.frame ||
        a.leg != b.leg || a.leg >= pilot.plan.count || a.phase != b.phase || a.phase >= OT_BRAKE ||
        a.clock != b.clock || a.clock > 100000u || a.established_orbit != b.established_orbit ||
        (a.phase == OT_DEPART && pilot.plan.launch.max_lead_mps > 0.))
        return false;
    const auto& left = first.control.wing;
    const auto& right = second.control.wing;
    if (left.protection || right.protection || left.returning || right.returning ||
        left.mode != right.mode || left.poor || right.poor)
        return false;
    M11Offer evidence[3]{};
    for (unsigned i = 0; i < 3; ++i) {
        const auto& m = samples.lane[i];
        evidence[i] = {pilot.previous, m.nav, m.density, m.speed};
    }
    M11Ballot compatible{};
    if (!m11_pick(evidence, 7u, &compatible) || compatible.pairs != 3u)
        return false;
    double rpy[3];
    euler11(samples.lane[lane].nav.q, rpy);
    shadow = {};
    shadow.route = {.frame = pilot.next - 1u,
                    .started = 1u,
                    .leg = a.leg,
                    .phase = a.phase,
                    .clock = a.clock,
                    .established_orbit = a.established_orbit};
    shadow.control.roll_ref = bound(rpy[0], -.24, .24);
    shadow.control.pitch_ref = bound(rpy[1], -.24, .24);
    return true;
}

static bool valid_rotor_reference(const F11RotorReference& rotor)
{
    if (rotor.evidence && !pair(rotor.evidence))
        return false;
    if (rotor.stage == F11_ROUTE_REFERENCE)
        return rotor.height_m == 0. && rotor.climb_mps == 0. && rotor.acceleration_mps2 == 0.;
    if (rotor.stage != F11_DEPARTURE_HOLD && rotor.stage != F11_TERMINAL_HOLD)
        return false;
    const double room = rotor.climb_mps < 0. ? rotor.height_m - 2. : 80. - rotor.height_m;
    return valid(rotor.height_m, 2., 80.) && valid(rotor.climb_mps, -1., 1.5) &&
           valid(rotor.acceleration_mps2, -.5, .5) &&
           room + 1.e-8 >= rotor.climb_mps * rotor.climb_mps;
}

static void apply_vertical(const F11RotorReference& reference, OtSetpoint& target)
{
    target.altitude = reference.height_m;
    target.climb = reference.climb_mps;
    target.climb_accel = reference.acceleration_mps2;
}

static bool departure_hold(const F11Pilot& pilot, const F11Sense& sample,
                           const F11RotorReference& reference, OtSetpoint& target)
{
    const auto& leg = pilot.plan.leg[0];
    const double north = sample.nav.p[0] - leg.start_n;
    const double east = sample.nav.p[1] - leg.start_e;
    const double c = rm11_cos(leg.start_course), s = rm11_sin(leg.start_course);
    if (pilot.plan.entry != OT_FROM_HOVER || leg.path.kind != OT_LINE ||
        rm11_hypot(north, east) > 15. || rm11_hypot(sample.nav.v[0], sample.nav.v[1]) > 5. ||
        fabs(reference.height_m + sample.nav.p[2]) > 5.)
        return false;
    target = {};
    target.request = {.frame = pilot.next, .intent = OT_VERTICAL, .path = leg.path};
    target.phase = OT_DEPART;
    target.progress = north * c + east * s;
    target.cross_track = east * c - north * s;
    target.remaining = leg.length - target.progress;
    target.acceleration = bound(-.25 * target.progress, -.8, .8);
    apply_vertical(reference, target);
    return true;
}

static bool prepare_route(const F11Pilot *s, const F11Sense *m, F11PilotLane *n, OtSetpoint *target,
                          unsigned brake, const F11PilotInput& frame,
                          wing::ApproachCrossing crossing = wing::ApproachCrossing::Local,
                          LaunchConstraint launch = LaunchConstraint::Local)
{
    const auto& rotor = frame.rotor;
    if (!n->route.started) {
        double rpy[3];
        euler11(m->nav.q, rpy);
        const double error = rpy[2] - s->plan.leg[0].start_course;
        if (fabs(rm11_atan2(rm11_sin(error), rm11_cos(error))) > .35)
            return false;
        if (s->plan.entry == OT_FROM_CRUISE) {
            if (m->wing_fraction < .80 || m->speed < 35.)
                return false;
            for (unsigned i = 0; i < 6; ++i)
                if (m->feedback.tilt[i] < 1.46)
                    return false;
        } else {
            if (fabs(m->wing_fraction) > .25)
                return false;
            for (unsigned i = 0; i < 6; ++i)
                if (m->feedback.tilt[i] > .08)
                    return false;
        }
        if (!n->control.wing.started) {
            n->control.roll_ref = bound(rpy[0], -.24, .24);
            n->control.pitch_ref = bound(rpy[1], -.24, .24);
        }
    }
    // Keep the forward acceleration clock stopped until an explicit
    // release. Attitude, rate control and allocation still run each frame.
    if (rotor.stage == F11_DEPARTURE_HOLD)
        return !n->route.started && departure_hold(*s, *m, rotor, *target);
    OtPosition position = {s->next,     m->nav.p[0],  m->nav.p[1], m->nav.v[0],
                           m->nav.v[1], -m->nav.p[2], brake};
    if (s->plan.launch.max_lead_mps > 0. && n->route.phase == OT_DEPART &&
        !opentriplex::departure_evidence(*m, s->previous, n->control, frame.thrust_limits, s->next,
                                         position.launch))
        return false;
    if (s->launch.active && n->route.phase == OT_DEPART && n->route.launch.initialized) {
        // A change of voter must not convert small differences in lead
        // limiting into a large speed step. Only use the published ramp.
        n->route.launch.speed_mps = s->launch.speed_mps;
        n->route.launch.acceleration_mps2 = s->launch.acceleration_mps2;
    }
    if (!wing::follow(&s->plan, &n->route, &position, target, crossing, launch))
        return false;
    if (rotor.stage == F11_TERMINAL_HOLD) {
        if (target->phase != OT_HOLD || target->leg + 1u != s->plan.count ||
            target->request.intent != OT_VERTICAL || s->plan.loiter_radius != 0.)
            return false;
        apply_vertical(rotor, *target);
    }
    const auto& selection = n->director;
    if (n->route.phase == OT_BRAKE && n->route.clock == 0u && selection.axes) {
        // Capture the active reference before relinquishing selected modes.
        // A direct jump to nominal cruise would demand a speed or height step.
        // If a rapidly advancing automatic gate interrupted rejoin, leave
        // the planned arrival and stop on the last accepted tangent.
        n->route.approach = {};
        return ot_capture_return(&n->route, &position, selection.course_rad, selection.speed_mps,
                                 selection.acceleration_mps2, selection.height_m,
                                 selection.climb_mps, target);
    }
    return true;
}
// Include the bank and air-vector projection of this lane. Never copy a
// speed floor from another channel or substitute the selected ground speed.
static double selection_floor(const F11Sense& measurement, double turn_mps2)
{
    double rpy[3];
    euler11(measurement.nav.q, rpy);
    const double north = measurement.nav.v[0] - measurement.wind[0];
    const double east = measurement.nav.v[1] - measurement.wind[1];
    const double down = measurement.nav.v[2] - measurement.wind[2];
    const double speed = rm11_hypot(rm11_hypot(north, east), down);
    const double projection = bound(measurement.speed / fmax(5., speed), .70, 1.);
    // Use the worse of current bank and planned orbit load, once.
    const double bank_projection =
        fmin(fmax(.75, rm11_cos(rpy[0])), F11_G / rm11_hypot(F11_G, turn_mps2));
    const double lift = .5 * measurement.density * wing::area * wing::cl_limit * bank_projection;
    return wing::speed_margin * sqrt(measurement.mass * F11_G / lift) / projection;
}

static bool guide(const F11Pilot& pilot, const F11PilotInput& input, unsigned lane,
                  F11PilotLane& next, Candidate& candidate)
{
    const auto& measurement = input.lane[lane];
    const auto& wing = next.control.wing;
    const auto& target = candidate.target;
    const bool last = target.leg + 1u == pilot.plan.count && pilot.plan.loiter_radius == 0.;
    const auto& leg = pilot.plan.leg[target.leg];
    const bool governing = !target.launch.flags && pilot.plan.wind_speed_margin_mps > 0. &&
                           leg.initial_h == leg.final_h && wing.mode == OT_WING &&
                           !wing.returning &&
                           (target.phase == OT_ENROUTE || target.phase == OT_LOITER);
    const double turn = governing && target.phase == OT_LOITER ? wing::planned_turn_limit : 0.;
    const bool ready = !target.launch.flags && wing.mode == OT_WING && !wing.returning &&
                       !wing.protection && !wing.energy_guard.held && !wing.flow.held &&
                       !wing.poor && wing.blend >= .90 && wing.lateral_blend >= .90 &&
                       wing.heading_blend >= .90 && measurement.wing_fraction >= .80;
    const OtModeInput data{
        .selection = input.selection,
        .ground = {measurement.nav.p[0], measurement.nav.p[1], measurement.nav.v[0],
                   measurement.nav.v[1], measurement.wind[0], measurement.wind[1], target.speed,
                   1.4},
        .wind_down = measurement.wind[2],
        .distance_to_gate = target.remaining -
                            (last ? fmax(pilot.plan.braking_distance, target.approach.gate_m) : 0.),
        .established = ready ? 1u : 0u,
        .min_tas_mps = ready || governing ? selection_floor(measurement, turn) : 0.,
        .wind_speed_margin_mps = governing ? pilot.plan.wind_speed_margin_mps : 0.,
        .corridor_held = wing.corridor.held,
    };
    return ot_select_modes(&next.director, &data, &candidate.target, &candidate.guidance);
}
static bool propose(const F11Pilot *s, const F11Sense *m, F11PilotLane *n, Candidate *candidate,
                    M11Offer *offer, const F11ThrustLimits& limits)
{
    const OtSetpoint *t = &candidate->target;
    const F11Target ref = {.speed = t->speed,
                           .acceleration = t->acceleration,
                           .altitude = t->altitude,
                           .climb = t->climb};
    const F11Flight flight = {.request = t->request,
                              .previous = s->previous,
                              .climb_accel = t->climb_accel,
                              .thrust_limits = limits};
    if (!f11_fly(&n->control, m, &ref, &flight, &candidate->action) ||
        candidate->action.wing.mode == OT_FALLBACK)
        return false;
    *offer = M11Offer{candidate->action.command, m->nav, m->density, m->speed};
    return true;
}
static bool same_segment(const OtSetpoint *a, const OtSetpoint *b)
{
    return a->leg == b->leg && a->phase == b->phase && a->diverted == b->diverted;
}

// Only the control calculation sees the latest incidence, load and
// energy protections. A previous good command is not takeover evidence
// for this frame. Recompute a revoked crossing from committed state, so
// neither the PID nor the wing filter integrates this observation twice.
static unsigned check_departure(const F11Pilot& pilot, const F11PilotInput& input,
                                unsigned computed, F11PilotLane next[3], Candidate c[3],
                                M11Offer offer[3], unsigned brake, unsigned& changed)
{
    unsigned blocked = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(computed & bit) || !c[i].target.launch.stable_samples)
            continue;
        const auto& wing = c[i].action.wing;
        if (!opentriplex::wing_ready(wing.mode, wing.flags, wing.blend, wing.lateral_blend,
                                     wing.heading_blend))
            blocked |= bit;
    }
    if (!blocked)
        return computed;
    const unsigned live = computed & ~pilot.quarantine;
    const bool wait = live != 7u && pair(live) && (blocked & live);
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        const bool local = blocked & bit;
        auto& launch = c[i].target.launch;
        if (!(computed & bit) || (!local && !(wait && (live & bit))))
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
        if (!prepare_route(&pilot, &input.lane[i], &lane, &replacement.target, brake, input,
                           wing::ApproachCrossing::Local, rule) ||
            replacement.target.phase != OT_DEPART || !guide(pilot, input, i, lane, replacement) ||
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
        if (!prepare_route(&pilot, &input.lane[i], &lane, &target, brake, input,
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
        if (!prepare_route(&pilot, &input.lane[i], &revised, &target, brake, input, rule) ||
            target.phase != OT_BRAKE || !(target.approach.flags & OT_APPROACH_ACTIVE))
            continue;
        next[i] = revised;
        c[i].target = target;
        changed |= bit;
        if (target.approach.flags & OT_APPROACH_RESTRICTED)
            restricted |= bit;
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

/* With offsets inside the position tolerance, one lane can reach a
 * waypoint or the start of braking one frame before its peers. Select
 * the majority's crossing decision. Only rerun the disagreeing cursor,
 * using the agreed point for this sample. Never copy another lane's
 * control state, estimates, yaw, demands or actuator commands. */
static unsigned align_gate(const F11Pilot *s, const F11PilotInput *in, unsigned paths,
                           F11PilotLane next[3], Candidate c[3], unsigned brake, unsigned *changed)
{
    unsigned live = paths & ~s->quarantine;
    *changed = 0;
    if (!pair(live))
        return F11_GATE_LOCAL;
    M11Offer geometry[3] = {};
    for (unsigned i = 0; i < 3; ++i)
        if (paths & (1u << i)) {
            const F11Sense *m = in->lane + i;
            geometry[i] = M11Offer{s->previous, m->nav, m->density, m->speed};
        }
    M11Ballot b;
    if (s->plan.launch.max_lead_mps > 0.) {
        for (unsigned i = 0; i < 3; ++i)
            if ((live & (1u << i)) && c[i].target.launch.flags) {
                if (!m11_pick(geometry, live, &b) || b.votes != live)
                    return F11_GATE_LOCAL;
                return align_departure(*s, *in, live, next, c, brake, *changed);
            }
    }
    if (s->plan.approach.deceleration_mps2 > 0. && m11_pick(geometry, live, &b) &&
        b.votes == live) {
        bool terminal = true;
        for (unsigned i = 0; i < 3; ++i)
            if ((live & (1u << i)) && !(c[i].target.approach.flags & OT_APPROACH_MONITORING))
                terminal = false;
        if (terminal)
            return align_terminal(*s, *in, live, next, c, brake, *changed);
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
            if (!prepare_route(s, &local, &revised, &target, brake, *in) ||
                (common && !same_segment(&target, &c[anchor].target)))
                continue;
            next[i] = revised;
            c[i].target = target;
            *changed |= 1u << i;
        }
    return !*changed ? F11_GATE_LOCAL : common ? F11_GATE_PAIR : F11_GATE_MIDPOINT;
}
static bool same_task(const Candidate *a, const Candidate *b, bool two_remaining = false)
{
    const unsigned approach = OT_APPROACH_ACTIVE | OT_APPROACH_RESTRICTED;
    const unsigned launch =
        OT_LAUNCH_ACTIVE | OT_LAUNCH_ABORT | OT_LAUNCH_ACQUIRED |
        ((a->target.launch.flags & OT_LAUNCH_ABORT) ? 0u : unsigned(OT_LAUNCH_PAUSE));
    return !((a->target.approach.flags ^ b->target.approach.flags) & approach) &&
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

unsigned f11_pilot_step(F11Pilot *s, const F11PilotInput *sample, F11PilotOutput *out)
{
    if (!s || !sample || !out || s->active != 1u || s->quarantine > 7u || s->brake > 1u ||
        s->consecutive_limited > 40u || sample->valid > 7u || sample->brake > 1u ||
        !f11_bounds(&s->previous) || !valid_rotor_reference(sample->rotor) ||
        !opentriplex::valid_thrust_bounds(s->previous, sample->thrust_limits))
        return F11_PILOT_INPUT;
    if (sample->frame != s->next)
        return F11_PILOT_SEQUENCE;
    for (unsigned i = 0; i < 3; ++i)
        if (s->lane[i].healthy > 19u)
            return F11_PILOT_INPUT;
    F11PilotLane next[3];
    memcpy(next, s->lane, sizeof next);
    Candidate candidates[3] = {};
    M11Offer proposed[3] = {};
    unsigned sensed = 0, paths = 0, computed = 0, brake = s->brake | sample->brake;
    unsigned resynchronized = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        const F11Sense *m = sample->lane + i;
        if (!(sample->valid & bit) || sample->sample_frame[i] != s->next || !usable(m))
            continue;
        sensed |= bit;
    }
    if (!pair(sensed))
        return F11_PILOT_SENSORS;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        if (!(sensed & bit))
            continue;
        const auto& cursor = next[i].route;
        if ((s->quarantine & bit) && sample->rotor.stage != F11_DEPARTURE_HOLD &&
            (!cursor.started || s->next - cursor.frame > 200u)) {
            if (sensed != 7u || !synchronize_cursor(*s, *sample, i, next[i]))
                continue;
            resynchronized |= bit;
        }
        if (!prepare_route(s, sample->lane + i, next + i, &candidates[i].target, brake, *sample))
            continue;
        paths |= bit;
    }
    if (!pair(paths))
        return F11_PILOT_PATH;
    // Preserve pre-alignment cursors. A lane whose subsequent control
    // calculation fails must not decide a waypoint or a brake crossing.
    F11PilotLane local[3];
    memcpy(local, next, sizeof local);
    OtSetpoint original[3] = {};
    for (unsigned i = 0; i < 3; ++i)
        original[i] = candidates[i].target;
    unsigned realigned;
    unsigned gate = align_gate(s, sample, paths, next, candidates, brake, &realigned);
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        computed = 0;
        for (unsigned i = 0; i < 3; ++i)
            if (paths & (1u << i)) {
                if (s->quarantine & (1u << i))
                    f11_reacquire(&next[i].control, candidates[i].target.request.intent,
                                  sample->frame);
                if (guide(*s, *sample, i, next[i], candidates[i]) &&
                    propose(s, sample->lane + i, next + i, candidates + i, proposed + i,
                            sample->thrust_limits))
                    computed |= 1u << i;
            }
        if (s->plan.launch.max_lead_mps > 0. && (computed == paths || attempt)) {
            unsigned revised = 0;
            computed =
                check_departure(*s, *sample, computed, next, candidates, proposed, brake, revised);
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
        gate = align_gate(s, sample, paths, next, candidates, brake, &realigned);
    }
    unsigned quarantine = s->quarantine | (7u ^ computed);
    unsigned eligible = computed & ~quarantine;
    for (unsigned i = 0; i < 3; ++i) {
        unsigned bit = 1u << i;
        if (!(computed & bit)) {
            next[i] = s->lane[i];
            next[i].healthy = 0;
        } else if (quarantine & bit) {
            unsigned a = (i + 1u) % 3u, b = (i + 2u) % 3u;
            bool matched = eligible == (7u ^ bit) && compatible(candidates, proposed, a, b) &&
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
    M11Ballot ballot;
    if (!choose(candidates, proposed, eligible, &ballot))
        return F11_PILOT_CONSENSUS;
    if (sample->rotor.evidence && !pair(ballot.votes & sample->rotor.evidence))
        return F11_PILOT_CONSENSUS;
    if (ballot.pairs == 1u)
        quarantine |= 7u ^ ballot.votes;
    const Candidate *chosen = candidates + ballot.selected;
    const unsigned limited = chosen->action.limited ? s->consecutive_limited + 1u : 0u;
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
    const F11PilotOutput reply = {.frame = s->next,
                                  .sensed = sensed,
                                  .computed = computed,
                                  .votes = ballot.votes,
                                  .selected = ballot.selected,
                                  .quarantine = quarantine,
                                  .brake = brake,
                                  .gate_rule = gate,
                                  .realigned = realigned,
                                  .target = chosen->target,
                                  .action = chosen->action,
                                  .guidance = chosen->guidance,
                                  .resynchronized = resynchronized & computed};
    memcpy(s->lane, next, sizeof next);
    s->previous = chosen->action.command;
    const auto& departure = chosen->target.launch;
    s->launch = (departure.flags & OT_LAUNCH_ACTIVE) &&
                        !(departure.flags & (OT_LAUNCH_ABORT | OT_LAUNCH_ACQUIRED))
                    ? F11LaunchReference{1u, departure.reference_mps, departure.acceleration_mps2}
                    : F11LaunchReference{};
    s->quarantine = quarantine;
    s->brake = brake;
    s->consecutive_limited = limited;
    ++s->next;
    *out = reply;
    return F11_PILOT_OK;
}
#endif
