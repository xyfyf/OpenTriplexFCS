// SPDX-License-Identifier: GPL-3.0-or-later
// 单通道输入、航线和控制 / Build an independent proposal per lane.
#include "PilotCycle.hpp"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "Reload.hpp"
#include "TurnDirector.hpp"
#include <string.h>
#include "tilt_internal.h"

namespace opentriplex::pilot
{
static bool usable(const F11Sense *m)
{
    /* The route follower has no reconfiguration authority for a failed
     * airframe. Do not run this nominal API through actuator faults. */
    if (m->unavailable || m->jammed || m->locked_surface || m->supply_lost ||
        m->inhibit_unloading || m->measured_vertical_load || m->synchronize || m->retain)
        return false;
    return usable_measurement(m);
}

bool usable_measurement(const F11Sense *m) noexcept
{
    if (m->layout > 1u || !f11_bounds(&m->feedback) || !valid(m->density, .7, 1.5) ||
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

bool valid_rotor_reference(const F11RotorReference& rotor)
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

bool prepare_route(const F11Pilot *s, const F11Sense *m, F11PilotLane *n, OtSetpoint *target,
                   unsigned brake, const F11PilotInput& frame, unsigned lane,
                   wing::ApproachCrossing crossing, LaunchConstraint launch, bool peer_pause)
{
    const auto& rotor = frame.rotor;
    wing::inherit_director_reference(*s, n->director);
    const bool repeated = frame.reused_feedback & (1u << lane);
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
    if (rotor.stage == F11_DEPARTURE_HOLD) {
        if (n->route.started || !departure_hold(*s, *m, rotor, *target))
            return false;
        target->request.min_projected_support = s->plan.min_projected_support;
        target->request.repeated_feedback = repeated;
        return true;
    }
    OtPosition position = {s->next,     m->nav.p[0],  m->nav.p[1], m->nav.v[0],
                           m->nav.v[1], -m->nav.p[2], brake};
    if (s->plan.launch.max_lead_mps > 0. && n->route.phase == OT_DEPART &&
        !opentriplex::departure_evidence(*m, s->previous, n->control, frame.thrust_limits, s->next,
                                         position.launch))
        return false;
    const bool carried = carry(*s, frame) & (1u << lane);
    // The departure counter already counts fresh samples below its
    // last step. Only a deferred final observation can finish on reuse.
    position.launch.repeated = repeated && !(carried && s->pending_launch);
    position.launch.hold_acceleration_mps2 = s->hold_acceleration_mps2;
    // A tangent crossing can enter the last straight this frame. Measure
    // before the route consumes a braking step, using committed residuals.
    if (brake || n->route.phase >= OT_BRAKE ||
        (s->plan.launch.max_lead_mps > 0. && n->route.phase == OT_DEPART) ||
        (s->plan.loiter_radius == 0. && n->route.leg + 2u >= s->plan.count)) {
        double rpy[3];
        euler11(m->nav.q, rpy);
        OtReloadReport observation{};
        if (!opentriplex::observe_reload(*m, s->previous, n->control, frame.thrust_limits, rpy[0],
                                         repeated, observation))
            return false;
        position.pause_braking = opentriplex::reload_blocks_braking(observation) ? 1u
                                 : peer_pause                                    ? 2u
                                                                                 : 0u;
    }
    if (s->launch.active && n->route.phase == OT_DEPART && n->route.launch.initialized) {
        // A change of voter must not convert small differences in lead
        // limiting into a large speed step. Only use the published ramp.
        n->route.launch.speed_mps = s->launch.speed_mps;
        n->route.launch.acceleration_mps2 = s->launch.acceleration_mps2;
    }
    if (s->approach.active && n->route.approach.active) {
        // Only the published reference can spend the next jerk budget.
        // Each lane retains its measured slope and its own shortage history.
        position.published_reference = 1u;
        auto& ref = n->route.approach;
        ref.speed_mps = s->approach.speed_mps;
        ref.braking_mps2 = s->approach.braking_mps2;
        ref.hold_acceleration_mps2 = s->approach.hold_acceleration_mps2;
    }
    if (s->tangent.active && n->route.tangent.active) {
        position.published_reference = 1u;
        auto& ref = n->route.tangent;
        ref.reshaped = s->tangent.reshaped;
        ref.speed_mps = s->tangent.speed_mps;
        ref.acceleration_mps2 = s->tangent.acceleration_mps2;
        ref.hold_acceleration_mps2 = s->tangent.hold_acceleration_mps2;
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
        if (!ot_capture_return(&n->route, &position, selection.course_rad, selection.speed_mps,
                               selection.acceleration_mps2, selection.height_m, selection.climb_mps,
                               target))
            return false;
    }
    target->request.repeated_feedback = repeated;
    target->request.carried_feedback = carried;
    return true;
}
bool guide(const F11Pilot& pilot, const F11PilotInput& input, unsigned lane, F11PilotLane& next,
           Candidate& candidate)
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
    const bool ready = !target.launch.flags && wing::cruise_authority(wing, measurement);
    double attitude[3];
    euler11(measurement.nav.q, attitude);
    const double level = ready || governing ? wing::level_tas_floor(measurement) : 0.;
    const double projection =
        fmin(fmax(.75, rm11_cos(attitude[0])), F11_G / rm11_hypot(F11_G, turn));
    const OtModeInput data{
        .selection = input.selection,
        .ground = {measurement.nav.p[0], measurement.nav.p[1], measurement.nav.v[0],
                   measurement.nav.v[1], measurement.wind[0], measurement.wind[1], target.speed,
                   1.4},
        .wind_down = measurement.wind[2],
        .distance_to_gate = target.remaining -
                            (last ? fmax(pilot.plan.braking_distance, target.approach.gate_m) : 0.),
        .established = ready ? 1u : 0u,
        .min_tas_mps = level / sqrt(projection),
        .wind_speed_margin_mps = governing ? pilot.plan.wind_speed_margin_mps : 0.,
        .corridor_held = wing.corridor.held,
        .bank_rad = attitude[0],
    };
    if (!wing::route_modes(pilot.plan, next.director, data, level, candidate.target,
                           candidate.guidance))
        return false;
    candidate.target.request.heading_selected =
        (candidate.guidance.selected & OT_LATERAL) && input.selection.lateral == OT_HEADING_SELECT;
    candidate.target.request.envelope = input.envelope;
    return true;
}
bool propose(const F11Pilot *s, const F11Sense *m, F11PilotLane *n, Candidate *candidate,
             M11Offer *offer, const F11ThrustLimits& limits, bool defer_moments)
{
    const OtSetpoint *t = &candidate->target;
    if (t->request.min_projected_support != s->plan.min_projected_support)
        return false;
    candidate->observation = m;
    candidate->moment_context = {s->previous, limits, s->plan.min_projected_support,
                                 s->plan.moment_floor};
    const F11Target ref = {.speed = t->speed,
                           .acceleration = t->acceleration,
                           .altitude = t->altitude,
                           .climb = t->climb};
    const F11Flight flight = {.request = t->request,
                              .previous = s->previous,
                              .climb_accel = t->climb_accel,
                              .thrust_limits = limits,
                              .moment_floor = s->plan.moment_floor,
                              .defer_moments = defer_moments,
                              .attitude_limits = s->plan.attitude_limits,
                              .rate_schedule = s->plan.rate_schedule,
                              .schedule_allocation = s->plan.schedule_allocation,
                              .cruise_split = s->plan.cruise_split};
    n->control.yaw = s->yaw;
    n->control.attitude = s->attitude;
    n->control.rate_history = s->rate_history;
    if (!f11_fly(&n->control, m, &ref, &flight, &candidate->action) ||
        candidate->action.wing.mode == OT_FALLBACK)
        return false;
    *offer = M11Offer{candidate->action.command, m->nav, m->density, m->speed};
    return true;
}

unsigned Cycle::prepare()
{
    memcpy(next, baseline.lane, sizeof next);
    brake = baseline.brake | input.brake;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = 1u << i;
        const F11Sense *m = input.lane + i;
        if (!(input.valid & bit) || input.sample_frame[i] != baseline.next || !usable(m))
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
        if ((baseline.quarantine & bit) && input.rotor.stage != F11_DEPARTURE_HOLD &&
            (!cursor.started || baseline.next - cursor.frame > 200u)) {
            if (sensed != 7u || !synchronize_cursor(baseline, input, i, next[i]))
                continue;
            resynchronized |= bit;
        }
        if (!prepare_route(&baseline, input.lane + i, next + i, &candidates[i].target, brake, input,
                           i))
            continue;
        paths |= bit;
    }
    if (!pair(paths))
        return F11_PILOT_PATH;
    return F11_PILOT_OK;
}
} // namespace opentriplex::pilot
#endif
