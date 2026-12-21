/* SPDX-License-Identifier: GPL-3.0-or-later
 * Research actuator movement limits. The QP and its independent physical
 * check see the same publication. No post-allocation clipping. */
#include "tilt_internal.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "RotorSupport.hpp"
#include "Reload.hpp"
#include "YawReference.hpp"
#include "SlipControl.hpp"
#include "WindReview.hpp"
#include "AttitudeReview.hpp"
#include "RateReview.hpp"
#include "ClimbPower.hpp"
#include "ThrustBounds.hpp"
#include "EnergyProtection.hpp"
#include "CorridorProtection.hpp"
#include "RollBudget.hpp"
#include "ProtectionVote.hpp"
#include "VectorDirector.hpp"
#include "BalanceDirector.hpp"
#include "MomentGuard.hpp"
#include "wing_internal.h"
#endif

bool f11_bounds(const F11Actuators *a)
{
    if (!a)
        return false;
    for (unsigned i = 0; i < 6; i++)
        if (!valid(a->thrust[i], 0., 7000.) || !valid(a->tilt[i], 0., F11_HALF_PI))
            return false;
    for (unsigned i = 0; i < 4; i++)
        if (!valid(a->surface[i], -.6, .6))
            return false;
    return true;
}

#if defined(OT_RATE_PID) && OT_RATE_PID
/* Up to 40 kN/s per healthy station and 2.8 rad/s per free surface.
 * The separate loss-of-station law has no authority in this nominal box. */
static constexpr double thrust_step = F11_THRUST_STEP_N, surface_step = F11_SURFACE_STEP_RAD;
void f11_reacquire(F11Law *s, unsigned intent, uint32_t frame)
{
    OtWing *w = &s->wing;
    const uint32_t delta = frame - w->frame;
    /* Only an already excluded lane that missed samples while established
     * in wing flight may requalify. Never erase a real protection request.
     * The stale stamp forces derivative and authority reset on this frame. */
    if (w->started && w->mode == OT_WING && !w->returning && !w->protection &&
        (intent == OT_OUTBOUND || intent == OT_CRUISE) && delta > 1u &&
        delta < UINT32_C(0x80000000)) {
        w->mode = OT_TRANSFER;
        w->stable = w->elapsed = w->poor = 0;
    }
}
bool f11_same_transfer(const F11Action *a, const F11Action *b)
{
    const OtWingCommand *x = &a->wing, *y = &b->wing;
    return !((x->flags ^ y->flags) & (OT_NO_AUTHORITY | OT_RETURN_LATCH | OT_ROTOR_SHORTFALL)) &&
           x->rotor.can_support == y->rotor.can_support &&
           x->flow.history.held == y->flow.history.held && x->flow.limiting == y->flow.limiting;
}
bool f11_same_authority(const F11Action *a, const F11Action *b, bool reentry)
{
    const OtWingCommand *x = &a->wing, *y = &b->wing;
    if (!f11_same_transfer(a, b) ||
        wing::compare_protection(*x, *y, false) == wing::Preference::Conflict)
        return false;
    /* Adjacent schedulers can cross an evidence threshold on different
     * frames. Active lanes still have to match in physical command space.
     * A quarantined candidate needs matching mode and authority as well. */
    return !reentry || (x->mode == y->mode && fabs(x->blend - y->blend) <= .05 &&
                        fabs(x->lateral_blend - y->lateral_blend) <= .05 &&
                        fabs(x->heading_blend - y->heading_blend) <= .05);
}
bool f11_constrain(const F11Sense *m, const F11Flight *flight, F11Problem *p)
{
    if (!m || !flight || !p || !f11_bounds(&flight->previous) ||
        !opentriplex::valid_thrust_bounds(flight->previous, flight->thrust_limits))
        return false;
    const F11Actuators *a = &flight->previous;
    for (unsigned j = 0; j < 6; ++j) {
        if (m->unavailable & (1u << j))
            continue;
        const double before = a->thrust[j];
        p->lo[j] = fmin(p->hi[j], fmax(p->lo[j], before - thrust_step));
        p->hi[j] = fmin(p->hi[j], opentriplex::thrust_upper_bound(*a, flight->thrust_limits, j));
        if (p->lo[j] > p->hi[j])
            return false;
        p->preference[j] = bound(p->preference[j], p->lo[j], p->hi[j]);
    }
    for (unsigned j = 0; j < 4; ++j) {
        if (m->locked_surface & (1u << j))
            continue;
        const double last = a->surface[j];
        p->lo[j + 6] = fmax(p->lo[j + 6], last - surface_step);
        p->hi[j + 6] = fmin(p->hi[j + 6], last + surface_step);
        /* Favor a continuous trim when dynamic pressure is very low. */
        p->preference[j + 6] =
            bound(last * (1. - .01 * (1. - smooth(m->speed, 3., 12.))), p->lo[j + 6], p->hi[j + 6]);
    }
    return true;
}

unsigned f11_slew_mask(const F11Sense *m, const F11Flight *flight, const F11Actuators *a)
{
    const F11Actuators *prev = &flight->previous;
    unsigned mask = 0;
    for (unsigned i = 0; i < 6; ++i)
        if (!(m->unavailable & (1u << i)) &&
            fabs(a->thrust[i] - prev->thrust[i]) >= thrust_step - 1.e-9)
            mask |= 1u << i;
    for (unsigned i = 0; i < 4; ++i)
        if (!(m->locked_surface & (1u << i)) &&
            fabs(a->surface[i] - prev->surface[i]) >= surface_step - 1.e-12)
            mask |= 1u << (6u + i);
    return mask;
}
// A valid actuator vector alone cannot make a damaged guidance or energy
// report usable by subsequent monitors. Check every published scalar.
static bool credible_guidance(const OtWingCommand& wing)
{
    const auto& track = wing.track;
    const double pi = 2. * F11_HALF_PI;
    const unsigned track_flags = OT_BANK_LIMIT | OT_WIND_LIMIT | OT_OUTSIDE_PATH;
    const bool fast = wing.measured_protection & OT_OVERSPEED;
    if ((wing.measured_protection & ~wing.flags) ||
        (wing.measured_protection &
         ~unsigned(OT_LOW_SPEED | OT_HIGH_ALPHA | OT_SINK | OT_OVERSPEED)) ||
        (wing.mode == OT_WING && wing.blend > 0. &&
         bool(wing.energy_guard.history.active) == fast) ||
        !::wing::valid_corridor_report(wing.corridor, wing.lateral_limit, track.lateral) ||
        !::wing::corridor_flags_match(wing.corridor, wing.flags) ||
        (wing.corridor.history.held && wing.roll_rate_ff != 0.) ||
        !::wing::valid_energy_report(wing.energy_guard) ||
        wing.energy_guard.permitted_mps != wing.climb_demand ||
        bool(wing.energy_guard.history.held) != bool(wing.flags & OT_ENERGY_DEFICIT) ||
        (wing.energy_guard.history.active && (wing.mode != OT_WING || wing.blend <= 0.)) ||
        !::wing::flow_consistent(wing) || (track.flags & ~track_flags) ||
        (track.flags & ~wing.flags) ||
        (wing.flags &
         ~static_cast<unsigned>(65535u | OT_LIFT_FORECAST | OT_CLIMB_LIMIT | OT_ALLOCATION_LIMIT |
                                OT_ROTOR_SHORTFALL | OT_TILT_SUPPORT_LIMIT | OT_FLOW_CAUTION |
                                OT_FLOW_LIMIT | OT_TRANSFER_PAUSED | OT_ENERGY_DEFICIT |
                                OT_CORRIDOR_HELD | OT_CORRIDOR_CORRECTION | OT_CORRIDOR_RESTRICTED |
                                OT_RELOAD_LIMITED | OT_WAIT_FOR_ROTORS | OT_VECTOR_LIMIT |
                                OT_READBACK_HOLD)))
        return false;
    // Recheck load sharing without the scheduler's pressure calculation.
    // Positive vertical acceleration cannot be counted twice as bank margin.
    const auto& load = wing.load;
    if (!valid(load.forecast_axial_mps, 0., 100.) ||
        !valid(load.forecast_reserve, 0., wing.reserve) || !valid(load.available_mps2, 0., 80.) ||
        !valid(load.climb_limit_mps2, 0., 2.) || !valid(load.vertical_mps2, F11_G, F11_G + 2.) ||
        !valid(load.requested_turn_mps2, -5., 5.) || !valid(load.tas_floor_mps, 0., 76.) ||
        !valid(load.tas_rate_feed_mps2, -3., 3.) ||
        load.vertical_mps2 != F11_G + fmax(0., wing.vertical_accel) ||
        (wing.blend > 0. && wing.vertical_accel > load.climb_limit_mps2) ||
        (wing.lateral_blend > 0. && fabs(track.lateral) > wing.lateral_limit) ||
        (wing.lateral_limit > 0. &&
         rm11_hypot(load.vertical_mps2, wing.lateral_limit) > load.available_mps2 + 1.e-9))
        return false;
    return valid(track.course, -pi, pi) && valid(track.bearing, -pi, pi) &&
           valid(track.turn_curvature, -.02, .02) &&
           valid(track.turn_gradient, -.000027, .000027) && valid(track.capture_weight, 0., 1.) &&
           valid(wing.roll_rate_ff, -.12 * wing.lateral_blend, .12 * wing.lateral_blend) &&
           valid(track.yaw, -pi, pi) && valid(track.curvature, -.02, .02) &&
           valid(track.error, -200000., 200000.) && valid(track.along, -170., 170.) &&
           valid(track.across, -170., 170.) && valid(track.intercept, -.60, .60) &&
           valid(track.crab, -.34, .34) && valid(track.bank, -.48, .48) &&
           valid(track.yaw_rate, -.09, .09) && valid(track.lateral, -5., 5.) &&
           valid(track.speed_air, 0., 123.) && valid(track.lookahead, 35., 180.) &&
           valid(wing.lateral_limit, 0., 5.) && valid(wing.rate_ff, -.11, .11) &&
           valid(wing.reserve, 0., 10.) && valid(wing.min_tas, 0., 150.) &&
           valid(wing.tas, 0., 180.) && valid(wing.tas_sp, 0., 77.) &&
           valid(wing.climb_demand, -3.5, 3.5) && valid(wing.pitch_upper, -.10, .21) &&
           valid(wing.thrust_accel, -2.1, 2.5) && valid(wing.vertical_accel, -2., 2.) &&
           isfinite(wing.energy) && isfinite(wing.balance) && isfinite(wing.power_sp) &&
           isfinite(wing.power_measured);
}

// Recover the angles from this lane's original velocity and wind. A
// plausible flow report from another lane or epoch is insufficient.
static bool matches_flow(const F11Sense& sample, const OtWingCommand& wing)
{
    const auto& flow = wing.flow;
    if (wing.mode == OT_FALLBACK || sample.speed < 25.)
        return !flow.history.active;
    double relative[3], air[3];
    for (unsigned i = 0; i < 3; ++i)
        relative[i] = sample.nav.v[i] - sample.wind[i];
    rotate11(sample.nav.q, relative, true, air);
    const double alpha = rm11_atan2(air[2], fmax(1., air[0]));
    const double beta = rm11_atan2(air[1], fmax(1., rm11_hypot(air[0], air[2])));
    double attitude[3];
    euler11(sample.nav.q, attitude);
    return flow.history.active && ::wing::flow_pitch_matches(flow, attitude[1]) &&
           flow.history.alpha_rad == alpha && flow.history.beta_rad == beta &&
           wing.lateral_limit <= 1.4 * flow.bank_fraction &&
           (!flow.limiting || wing.roll_rate_ff == 0.) &&
           wing.pitch_upper <= flow.pitch_ceiling_rad;
}

// Re-project the selected sample on the original route, independently
// of any selected heading. Reject even a self-consistent report from
// another path or another lane.
static bool matches_corridor(const F11Sense& sample, const OtFlightRequest& request,
                             const OtWingCommand& wing)
{
    if (!::wing::valid_corridor_request(request))
        return false;
    const auto& report = wing.corridor;
    const bool expected =
        request.corridor.half_width_m > 0. && wing.mode == OT_WING && wing.lateral_blend >= .90;
    if (!expected)
        return !report.active;
    const OtTrackSample data = {.north = sample.nav.p[0],
                                .east = sample.nav.p[1],
                                .vn = sample.nav.v[0],
                                .ve = sample.nav.v[1],
                                .lateral_budget = 1.4};
    OtTrack observed{};
    double attitude[3];
    euler11(sample.nav.q, attitude);
    if (!report.active || !ot_track(&request.corridor_path, &data, &observed))
        return false;
    const auto roll = opentriplex::roll_observation(
        observed.course, attitude[0], wing.load.vertical_mps2, sample.wind[0], sample.wind[1]);
    return report.bank_rad == roll.bank_rad && report.vertical_mps2 == roll.vertical_mps2 &&
           report.wind_along_mps == roll.wind_along_mps &&
           report.wind_across_mps == roll.wind_across_mps &&
           report.limits.half_width_m == request.corridor.half_width_m &&
           report.limits.response_s == request.corridor.response_s &&
           report.error_m == observed.error && report.course_rad == observed.course &&
           report.along_mps == observed.along && report.across_mps == observed.across &&
           report.curvature_per_m == observed.curvature;
}

// Reconstruct the physical observation from the original sample. The
// stateful caller separately verifies the committed residuals and count.
static bool matches_reload(const F11Sense& sample, const F11Flight& flight,
                           const OtWingCommand& wing)
{
    using namespace opentriplex;
    const auto& r = wing.reload;
    const auto& request = flight.request;
    const bool returning = wing.mode == OT_RELOAD || wing.mode == OT_DECELERATE;
    const bool release = r.flags & OT_RELOAD_RELEASE;
    if (!valid_reload_report(r) || request.repeated_feedback > 1u || request.defer_release > 1u ||
        bool(request.defer_release) != bool(r.flags & OT_RELOAD_PEER) ||
        request.pair_release > 1u ||
        bool(request.pair_release) != bool(r.flags & OT_RELOAD_PAIRED) ||
        bool(wing.flags & OT_WAIT_FOR_ROTORS) != returning ||
        bool(r.flags) != (returning || release) ||
        bool(wing.flags & OT_RELOAD_LIMITED) != (returning && reload_blocks_braking(r)))
        return false;
    if (!r.flags)
        return true;
    if ((release && wing.mode != OT_ROTOR) ||
        (r.samples && (request.intent != OT_VERTICAL || wing.blend != 0. ||
                       (!release && wing.mode != OT_DECELERATE))) ||
        ((r.flags & OT_RELOAD_TILT) && !(wing.flags & OT_TILT_LAG)))
        return false;
    F11Law previous{};
    previous.residual[0] = r.previous_thrust_residual_n;
    previous.residual[2] = r.previous_pitch_residual_nm;
    double rpy[3];
    euler11(sample.nav.q, rpy);
    OtReloadReport measured{};
    return observe_reload(sample, flight.previous, previous, flight.thrust_limits, rpy[0],
                          request.repeated_feedback != 0u, measured) &&
           same_reload_observation(r, measured);
}

static bool credible_reference(const F11Sense& sample, const F11Flight& flight,
                               const F11Action& action)
{
    double norm = 0.;
    for (double component : sample.nav.q)
        norm += component * component;
    if (!valid(norm, .9999, 1.0001) || !valid(sample.mass, 1600., 3000.) ||
        !valid(sample.wing_fraction, -1., 2.) || !valid(action.roll_ref, -.24, .24) ||
        !valid(action.pitch_ref, -.24, .24) || !valid(flight.climb_accel, -.5, .5))
        return false;
    for (unsigned i = 0; i < 3; ++i)
        if (!valid(sample.nav.omega[i], -2., 2.) || !valid(sample.cg[i], -.35, .35) ||
            !valid(sample.nav.p[i], -5000., i == 0 ? 10000. : 5000.) ||
            !valid(sample.nav.v[i], -100., 100.) || !valid(sample.wind[i], -30., 30.))
            return false;
    const auto& wing = action.wing;
    const bool limited = action.limited || opentriplex::moment_blocked(action) ||
                         (wing.flags & OT_VECTOR_LIMIT) ||
                         (action.thrust_vector.flags &&
                          wing.rotor.combined_fraction < action.thrust_vector.floor_fraction);
    if ((limited && wing.reload.samples) ||
        (!limited && (wing.reload.flags & OT_RELOAD_COMMAND_LIMIT)))
        return false;
    double attitude[3]{};
    euler11(sample.nav.q, attitude);
    if (!opentriplex::review_climb_power(
            sample, flight.previous, flight.thrust_limits, flight.request.min_projected_support,
            wing.mode, wing.flags, wing.blend, attitude[0], wing.load.tas_rate_feed_mps2,
            wing.energy_guard, wing.climb_power))
        return false;
    if (!credible_guidance(wing) || !matches_flow(sample, wing) ||
        !::wing::matches_wind_observation(sample, flight, wing) ||
        !::wing::matches_slip_observation(sample, flight, wing) ||
        !matches_reload(sample, flight, wing) || !matches_corridor(sample, flight.request, wing) ||
        !::wing::valid_preview(flight.request))
        return false;
    const auto& turn = flight.request.turn;
    const double reference = turn.half_width_m > 0. ? turn.curvature_per_m : wing.track.curvature;
    if (reference != wing.track.turn_curvature ||
        turn.gradient_per_m2 != wing.track.turn_gradient ||
        (turn.half_width_m == 0. && wing.roll_rate_ff != 0.))
        return false;
    const unsigned intent = flight.request.intent;
    const bool paused = flight.request.pause_transfer || flight.request.await_readback_pair;
    if (flight.request.pause_transfer > 1u || flight.request.await_readback_pair > 1u ||
        flight.request.carried_feedback > 1u ||
        (flight.request.carried_feedback &&
         (!flight.request.repeated_feedback || flight.request.await_readback_pair ||
          (intent != OT_OUTBOUND && intent != OT_CRUISE))) ||
        bool(flight.request.pause_transfer) != bool(wing.flags & OT_TRANSFER_PAUSED) ||
        bool(flight.request.await_readback_pair) != bool(wing.flags & OT_READBACK_HOLD) ||
        (flight.request.pause_transfer && intent != OT_OUTBOUND) ||
        (flight.request.await_readback_pair && intent != OT_OUTBOUND && intent != OT_CRUISE) ||
        (paused && wing.tilt_ceiling > flight.previous.tilt[0]))
        return false;
    if (flight.request.wind_blocked > 1u ||
        (flight.request.wind_blocked && (intent != OT_CRUISE || !(wing.flags & OT_WIND_LIMIT))))
        return false;
    if (wing.mode == OT_FALLBACK)
        return true;
    // The energy guard receives the already power-limited climb request.
    // A positive feed may not step past that ceiling in this sample.
    const bool at_ceiling =
        wing.climb_power.flags &&
        wing.energy_guard.requested_mps + F11_DT * fmax(0., flight.climb_accel) >=
            wing.climb_power.ceiling_mps;
    const double feed = (wing.energy_guard.history.held || at_ceiling)
                            ? fmin(0., flight.climb_accel)
                            : flight.climb_accel;
    const double demand = 2.05 * (wing.energy_guard.permitted_mps + sample.nav.v[2]) + feed;
    const double ceiling =
        wing.blend > 0. || (wing.flags & OT_CLIMB_LIMIT) ? wing.load.climb_limit_mps2 : 2.;
    if (wing.climb_feed_mps2 != feed || wing.vertical_accel != bound(demand, -2., ceiling))
        return false;
    const bool returning = wing.mode == OT_RELOAD || wing.mode == OT_DECELERATE;
    if (returning != bool(wing.flags & OT_RETURN_LATCH))
        return false;
    if (intent == OT_INBOUND && !returning)
        return false;
    if (intent == OT_VERTICAL && !returning && wing.mode != OT_ROTOR)
        return false;
    if ((intent == OT_CRUISE || intent == OT_OUTBOUND) && wing.mode == OT_ROTOR)
        return false;
    return true;
}
bool f11_publication_ok(const F11Sense *m, const F11Flight *flight, const F11Action *y)
{
    if (!m || !flight || !y ||
        !opentriplex::valid_thrust_bounds(flight->previous, flight->thrust_limits) ||
        !credible_reference(*m, *flight, *y) || !opentriplex::matches_attitude(*m, *flight, *y) ||
        !opentriplex::matches_rates(*m, *flight, *y) || !f11_bounds(&flight->previous) ||
        !wing::valid_projected_support(flight->request.min_projected_support) ||
        !opentriplex::review_allocated_tilt(*m, *flight, *y) ||
        !opentriplex::review_moments(*m, *flight, *y) ||
        !opentriplex::review_balance(*m, flight->previous, flight->thrust_limits, y->command,
                                     y->thrust_vector, y->balance) ||
        !f11_recheck(m, y))
        return false;
    const auto& envelope = flight->request.envelope;
    if (!wing::valid_cruise_split(flight->cruise_split) || !wing::valid_envelope(envelope) ||
        (envelope.active &&
         (y->wing.tilt_ceiling > envelope.tilt_ceiling_rad ||
          (envelope.hold && y->wing.tilt_ceiling > flight->previous.tilt[0]) ||
          y->wing.load.climb_limit_mps2 > F11_G * (envelope.positive_load_g - 1.) ||
          (y->wing.blend > 0. && hypot(y->wing.load.vertical_mps2, y->wing.lateral_limit) >
              F11_G * envelope.positive_load_g + 1.e-9))))
        return false;
    if (flight->schedule_allocation > 1u ||
        y->surface_priority != (flight->schedule_allocation && !y->moment_hold
                                    ? f11_surface_priority(*m, y->wing)
                                    : 0.))
        return false;
    const F11Actuators *last = &flight->previous, *a = &y->command;
    const double heading = flight->request.heading_limit;
    if (!valid(heading, 0., 2. * F11_HALF_PI) ||
        !valid(y->yaw_ref, -2. * F11_HALF_PI, 2. * F11_HALF_PI) ||
        !valid(y->yaw_rate_rad_s, -opentriplex::maximum_yaw_rate_rad_s,
               opentriplex::maximum_yaw_rate_rad_s) ||
        (heading > 0. && heading < 2. * F11_HALF_PI &&
         (fabs(y->yaw_ref) > heading ||
          fabs(y->yaw_ref + F11_DT * y->yaw_rate_rad_s) > heading + 1.e-12 ||
          (fabs(y->yaw_ref) == heading && y->yaw_ref * y->yaw_rate_rad_s > 0.))))
        return false;
    if (flight->request.intent > OT_INHIBIT || y->wing.mode > OT_FALLBACK ||
        !valid(y->wing.blend, 0., 1.) || !valid(y->wing.lateral_blend, 0., y->wing.blend) ||
        !valid(y->wing.heading_blend, 0., y->wing.blend) || !valid(y->wing.tilt_rate, 0., .34) ||
        !valid(y->wing.tilt_ceiling, 0., F11_HALF_PI))
        return false;
    /* In degraded operation the existing jam synchronization and retained
     * collective solver take precedence over the normal movement box. */
    const bool degraded = flight->request.intent == OT_INHIBIT || m->unavailable ||
                          m->supply_lost || m->jammed || m->locked_surface || m->synchronize ||
                          m->retain || m->inhibit_unloading;
    if (degraded != (y->wing.mode == OT_FALLBACK) ||
        degraded != !!(y->wing.flags & OT_NO_AUTHORITY))
        return false;
    if (flight->bounded_recovery) {
        const unsigned fault = m->unavailable | m->jammed;
        if (flight->bounded_recovery != 1u || !degraded || !fault || (fault & (fault - 1u)) ||
            (m->unavailable && m->jammed) || m->locked_surface || m->supply_lost || m->retain ||
            bool(m->jammed) != m->synchronize || flight->request.intent != OT_INHIBIT ||
            y->wing.blend != 0. || y->slew_mask != f11_slew_mask(m, flight, a))
            return false;
        double fixed = 0.;
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            if (m->jammed & (1u << i))
                fixed = m->feedback.tilt[i];
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            const double step = a->tilt[i] - last->tilt[i];
            const double expected = m->jammed
                                        ? bound(fixed - last->tilt[i], -.30 * F11_DT, .30 * F11_DT)
                                        : 0.;
            if (!(m->jammed & (1u << i)) && fabs(step - expected) > 1.e-12)
                return false;
            if (!(m->unavailable & (1u << i)) &&
                (fabs(a->thrust[i] - last->thrust[i]) > F11_THRUST_STEP_N + 1.e-9 ||
                 a->thrust[i] > opentriplex::thrust_upper_bound(*last, flight->thrust_limits, i)))
                return false;
        }
        for (unsigned i = 0; i < F11_SURFACES; ++i)
            if (fabs(a->surface[i] - last->surface[i]) > F11_SURFACE_STEP_RAD + 1.e-12)
                return false;
        return true;
    }
    if (degraded)
        return !flight->thrust_limits.active && !y->slew_mask && y->wing.blend == 0.;
    // The scheduler cannot loosen its own ceiling after the vote. Rebuild
    // the support estimate from the original sample and publication.
    OtRotorSupport expected{};
    const auto& reported = y->wing.rotor;
    const bool returning = y->wing.mode == OT_RELOAD || y->wing.mode == OT_DECELERATE ||
                           (y->wing.reload.flags & OT_RELOAD_RELEASE);
    const unsigned intent = flight->request.intent;
    const bool hold_tilt =
        returning ||
        (!flight->request.carried_feedback &&
         (flight->request.repeated_feedback || flight->request.await_readback_pair) &&
         (intent == OT_OUTBOUND || intent == OT_CRUISE));
    if (!opentriplex::rotor_support(*m, *last, expected, flight->thrust_limits) ||
        reported.active != 1u || reported.can_support != expected.can_support ||
        reported.tilt_ceiling != expected.tilt_ceiling ||
        reported.measured_fraction != expected.measured_fraction ||
        reported.combined_fraction != expected.combined_fraction ||
        reported.thrust_bound_n != expected.thrust_bound_n ||
        y->wing.tilt_ceiling > expected.tilt_ceiling ||
        (hold_tilt && y->wing.tilt_ceiling > last->tilt[0]) ||
        ((!expected.can_support ||
          (flight->request.min_projected_support > 0. &&
           expected.combined_fraction < flight->request.min_projected_support)) &&
         !(y->wing.flags & OT_ROTOR_SHORTFALL)))
        return false;
    const double rate = returning ? opentriplex::maximum_return_tilt_rate : .34;
    const double step = rate * F11_DT;
    if (y->wing.tilt_rate != rate)
        return false;
    if (flight->request.min_projected_support > 0.) {
        const bool shortfall = !expected.can_support ||
                               expected.combined_fraction < flight->request.min_projected_support;
        const double proposed = y->thrust_vector.proposed_tilt_rad;
        if (shortfall != bool(y->wing.flags & OT_ROTOR_SHORTFALL) ||
            proposed > fmax(expected.tilt_ceiling, last->tilt[0] - step) + 1.e-12 ||
            ((shortfall || flight->request.pause_transfer) &&
             (y->wing.tilt_ceiling > last->tilt[0] || proposed > last->tilt[0])))
            return false;
    }
    if (y->wing.flow.history.held && y->wing.mode != OT_DECELERATE && y->wing.mode != OT_ROTOR &&
        y->wing.tilt_ceiling > last->tilt[0])
        return false;
    if (y->slew_mask != f11_slew_mask(m, flight, a))
        return false;
    for (unsigned i = 0; i < 6; ++i) {
        const double change = a->thrust[i] - last->thrust[i];
        const double cap = f11_cap_at(m->layout, m->supply_lost, i, m->winding);
        if (flight->thrust_limits.active && a->thrust[i] > flight->thrust_limits.upper_n[i])
            return false;
        if (change > thrust_step + 1.e-9)
            return false;
        if (change < -thrust_step - 1.e-9 && a->thrust[i] != cap && !(m->unavailable & (1u << i)))
            return false;
        if ((hold_tilt && a->tilt[i] > last->tilt[i]) ||
            fabs(a->tilt[i] - last->tilt[i]) > step + 1.e-12 ||
            a->tilt[i] > fmax(y->wing.tilt_ceiling, last->tilt[i] - step) + 1.e-12)
            return false;
    }
    for (unsigned i = 0; i < 4; ++i)
        if (!(m->locked_surface & (1u << i)) &&
            fabs(a->surface[i] - last->surface[i]) > surface_step + 1.e-12)
            return false;
    return true;
}
#endif
