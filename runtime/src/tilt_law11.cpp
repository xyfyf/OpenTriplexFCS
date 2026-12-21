/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic, local path-tracking transition. Only measured/estimated
 * variables and a reference enter this law. No fault-injection interface. */
#include "tilt_internal.h"
#include "Effectiveness.hpp"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "RotorSupport.hpp"
#include "Reload.hpp"
#include "YawReference.hpp"
#include "AttitudeReview.hpp"
#include "VectorDirector.hpp"
#include "BalanceDirector.hpp"
#include "MomentGuard.hpp"
#include "RateFeedback.hpp"
#include "BodyRateControl.hpp"
#include "AirPathPower.hpp"
#include "ClimbPower.hpp"
#include "wing_internal.h"
#endif
#include <stddef.h>

static bool inputs(const F11Law *s, const F11Sense *m, const F11Target *r, bool managed)
{
    if (!s || !m || !r || !f11_bounds(&m->feedback) || (!managed && s->steps >= V11_MAX_FRAMES) ||
        !valid(s->speed_i, -.75, .75) || !valid(s->height_i, -1., 1.) ||
        !valid(s->crab, -.18, .18) || !valid(s->pitch_ref, -.24, .24) ||
        !valid(s->roll_ref, -.24, .24) || !valid(s->tilt_ref, 0., F11_HALF_PI) ||
        !valid(m->speed, 0., 100.) || !valid(m->winding, m->supply_lost ? .20 : 0., .70) ||
        !valid(m->mass, 1600., 3000.) || !valid(m->density, .7, 1.5) ||
        !valid(m->wing_fraction, -1., 2.) || m->unavailable > 63 || m->jammed > 63 ||
        m->locked_surface > 15 || m->supply_lost > 15 || m->layout > 1 ||
        !valid(r->altitude, 0., 80.) || !valid(r->climb, -4., 4.) ||
        !valid(r->course, managed ? -2. * F11_HALF_PI : -.53, managed ? 2. * F11_HALF_PI : .53) ||
        !valid(r->course_rate, managed ? -.09 : -.03, managed ? .09 : .03) ||
        !valid(r->path_n, -5000., 10000.) || !valid(r->path_e, -5000., 5000.) ||
        !valid(r->speed, 0., 80.) || !valid(r->acceleration, -3., 3.))
        return false;
    const C10Estimate *e = &m->nav;
    double n = 0.;
    for (unsigned i = 0; i < 4; i++)
        n += e->q[i] * e->q[i];
    if (!valid(n, .9999, 1.0001))
        return false;
    for (unsigned i = 0; i < 3; i++)
        if (!valid(e->p[i], -5000., i == 0 ? 10000. : 5000.) || !valid(e->v[i], -100., 100.) ||
            !valid(e->omega[i], -2., 2.) || !valid(m->wind[i], -30., 30.) ||
            !valid(m->cg[i], -.35, .35))
            return false;
    return true;
}

static double rate_limit(double actual, double goal, double rate)
{
    return actual + bound(goal - actual, -rate * F11_DT, rate * F11_DT);
}
typedef struct {
    double rpy[3], air[3], qS, alpha, beta, along, up, wing, side;
} AirframeEstimate;
/* Restricted linear wing estimate. The plant separately includes post-stall
 * decay, shifted CG, nonlinear drag and actual actuator dynamics. */
static void atmosphere(const F11Sense *m, AirframeEstimate *e)
{
    euler11(m->nav.q, e->rpy);
    double v[3];
    for (unsigned i = 0; i < 3; i++)
        v[i] = m->nav.v[i] - m->wind[i];
    rotate11(m->nav.q, v, true, e->air);
    double u = m->speed;
    e->qS = .5 * m->density * u * u * 14.;
    e->alpha = rm11_atan2(e->air[2], fmax(1., e->air[0]));
    e->beta = rm11_atan2(e->air[1], fmax(1., rm11_hypot(e->air[0], e->air[2])));
    double cl = bound(.22 + 4. * e->alpha, -.9, 1.2);
    double drag = e->qS * (.04 + .065 * cl * cl);
    double lift = e->qS * cl;
    double sa = rm11_sin(e->alpha), ca = rm11_cos(e->alpha),
           d = .5 * m->density * rm11_hypot(u, e->air[2]);
    double force[3] = {lift * sa - drag * ca - d * .95 * e->air[0],
                       -.4 * e->qS * e->beta - d * 2.7 * e->air[1],
                       -lift * ca - drag * sa - d * 2.5 * e->air[2]};
    double ned[3];
    rotate11(m->nav.q, force, false, ned);
    e->along = force[0];
    e->side = force[1];
    e->up = -force[2];
    e->wing = -ned[2];
}

#if defined(OT_RATE_PID) && OT_RATE_PID
static bool managed_reference(F11Law *s, const F11Sense *m, const AirframeEstimate *e,
                              const F11Flight *flight, F11Target *r, F11Action *y,
                              wing::AllocationHold hold)
{
    if (!f11_bounds(&flight->previous))
        return false;
    OtWingInput x = {};
    x.request = flight->request;
    x.track = OtTrackSample{m->nav.p[0], m->nav.p[1], m->nav.v[0], m->nav.v[1],
                            m->wind[0],  m->wind[1],  r->speed,    1.4};
    x.height_sp = r->altitude;
    x.climb_sp = r->climb;
    x.accel_sp = r->acceleration;
    x.climb_accel_sp = flight->climb_accel;
    x.altitude = -m->nav.p[2];
    x.climb = -m->nav.v[2];
    x.airspeed = m->speed;
    x.bank = e->rpy[0];
    x.pitch = e->rpy[1];
    x.alpha = e->alpha;
    x.beta = e->beta;
    x.wind_down = m->wind[2];
    x.wind_stamp = m->wind_stamp;
    x.heading_rad = e->rpy[2];
    x.mass = m->mass;
    x.density = m->density;
    x.support = m->wing_fraction;
    x.degraded = m->retain || m->synchronize || m->inhibit_unloading || m->unavailable ||
                 m->jammed || m->locked_surface || m->supply_lost;
    x.tilt_min = F11_HALF_PI;
    x.tilt_command = flight->previous.tilt[0];
    for (unsigned j = 0; j < 6; ++j) {
        x.tilt_min = fmin(x.tilt_min, m->feedback.tilt[j]);
        x.tilt_max = fmax(x.tilt_max, m->feedback.tilt[j]);
        if (!x.degraded && fabs(flight->previous.tilt[j] - x.tilt_command) > 1.e-9)
            return false;
    }
    x.thrust_deficit = s->residual[0];
    x.pitch_deficit = s->residual[2];
    x.gyro_valid = !m->fixed_heading;
    x.body_q_rad_s = m->nav.omega[1];
    x.body_r_rad_s = m->nav.omega[2];
    x.yaw_deficit_nm = s->residual[3];
    if (!x.degraded && flight->request.intent != OT_INHIBIT &&
        !opentriplex::rotor_support(*m, flight->previous, x.rotor, flight->thrust_limits))
        return false;
    wing::EnergyRetained retained{};
    const bool vector =
        !x.degraded && x.request.intent != OT_INHIBIT && x.request.min_projected_support > 0.;
    // This projection uses the air path. The vector collective below
    // intentionally uses the ground path for trajectory acceleration.
    if (vector && (x.request.intent == OT_CRUISE || x.request.intent == OT_OUTBOUND)) {
        const auto path = opentriplex::power_path(*m, flight->previous, flight->thrust_limits,
                                                  x.request.min_projected_support);
        if (!path)
            return false;
        x.power_path = *path;
    }
    if (!wing::advance_wing(&s->wing, &x, &y->wing, hold, vector ? &retained : nullptr))
        return false;
    s->force_trial = {};
    if (vector && y->wing.mode != OT_FALLBACK) {
        s->force_trial.active = 1u;
        s->force_trial.retained.power_w_kg = retained.power_w_kg;
        s->force_trial.retained.balance_mps = retained.balance_mps;
        const auto& power = y->wing.climb_power;
        if (power.flags)
            s->force_trial.climb = {1u, power.tas_rate_mps2, power.ceiling_mps};
    }
    const auto& evidence = y->wing.reload;
    if (evidence.flags && (evidence.previous_thrust_residual_n != s->residual[0] ||
                           evidence.previous_pitch_residual_nm != s->residual[2]))
        return false;
    if (!x.degraded)
        s->tilt_ref = x.tilt_command;
    const OtTrack *t = &y->wing.track;
    r->course = t->course;
    r->course_rate = bound(r->speed * t->turn_curvature, -.09, .09);
    /* Project onto the local tangent. The rotor and wing laws can now
     * share the same path error, including on a clockwise orbit. */
    r->path_n = m->nav.p[0] + t->error * rm11_sin(t->course);
    r->path_e = m->nav.p[1] - t->error * rm11_cos(t->course);
    return true;
}
#endif

namespace
{
// 纵向链路 / Longitudinal control. Navigation uses down-positive NED.
// This chain converts once to positive-up height, climb and acceleration.
struct AccelerationDemand {
    double forward_mps2;
    double up_mps2;
};

struct TrimForces {
    double vertical_n;
    double forward_n;
    double lift_pressure_area_n;
    double flight_path_rad;
    double equivalent_speed_mps;
};

struct PitchSolution {
    double pitch_rad;
    double wing_weight;
    double fixed_tilt_rad;
};

AccelerationDemand acceleration_demand(F11Law& state, const F11Sense& sample,
                                       const F11Target& target, double climb_accel,
                                       [[maybe_unused]] const F11Action& action)
{
    const double along_speed = along11(sample.nav.v, target.course);
    const double speed_error = target.speed - along_speed;
    const double height_error = target.altitude + sample.nav.p[2];
    const double climb_error = target.climb + sample.nav.v[2];
    double forward = bound(target.acceleration + .72 * speed_error + state.speed_i, -2.1, 2.5);
    const double feedback = 1.40 * height_error + 2.05 * climb_error + state.height_i;
    double up = bound(climb_accel == 0. ? feedback : feedback + climb_accel, -2., 2.);
    double rotor_weight = 1.;
#if defined(OT_RATE_PID) && OT_RATE_PID
    // 先混合加速度，再统一配平和分配。两套控制律不会分别驱动电机。
    // Blend before solving trim. There is one actuator solve for all modes.
    const auto& wing = action.wing;
    const bool climb_limited = wing.energy_guard.history.held ||
                               opentriplex::at_climb_ceiling(wing.climb_power, climb_accel);
    if (wing.blend > 0.) {
        rotor_weight = 1. - wing.blend;
        forward += wing.blend * (wing.thrust_accel - forward);
        up += wing.blend * (wing.vertical_accel - up);
        // An unrestrained 5% rotor share must not put a prohibited
        // climb or acceleration back into the combined demand.
        if (climb_limited)
            up = fmin(up, wing.vertical_accel);
        state.speed_i *= 1. - wing.blend * F11_DT / 2.;
        state.height_i *= 1. - wing.blend * F11_DT / 2.;
    }
#endif
    // Scalar controllers only have the previous axial residual. Vector
    // control first computes a trial, then uses the current issued split.
    bool integrate = fabs(state.residual[0]) < 150.;
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (state.force_trial.active) {
        state.force_trial.retained.speed_mps2 = state.speed_i;
        state.force_trial.retained.height_mps2 = state.height_i;
        integrate = true;
    }
#endif
    if (integrate) {
        const double correction = rotor_weight * .12 * F11_DT * speed_error;
        double next_speed_i = bound(state.speed_i + correction, -.75, .75);
#if defined(OT_RATE_PID) && OT_RATE_PID
        if (action.wing.flags & OT_TRANSFER_PAUSED) {
            // Permit unwind, including a last partial step to zero.
            // Never accumulate in the opposite direction during a pause.
            next_speed_i = bound(next_speed_i, fmin(state.speed_i, 0.), fmax(state.speed_i, 0.));
        }
#endif
        if (fabs(speed_error) < 1.6 && fabs(forward) < 2.1)
            state.speed_i = next_speed_i;
        bool add_height = true;
#if defined(OT_RATE_PID) && OT_RATE_PID
        if (climb_limited && height_error > 0.)
            add_height = false;
#endif
        if (add_height && fabs(height_error) < 1.5 && fabs(up) < 2.)
            state.height_i =
                bound(state.height_i + rotor_weight * .32 * F11_DT * height_error, -1., 1.);
    }
    return {forward, up};
}

TrimForces required_forces(const F11Sense& sample, const F11Target& target,
                           const AirframeEstimate& air, AccelerationDemand demand)
{
    const double vertical =
        sample.mass * (F11_G + demand.up_mps2) / fmax(.90, rm11_cos(air.rpy[0]));
    const double lift_coefficient = bound(.22 + 4. * air.alpha, -.9, 1.2);
    const double drag = air.qS * (.04 + .065 * lift_coefficient * lift_coefficient + .95 / 14.);
    const double forward = sample.mass * demand.forward_mps2 + drag;
    const double ground_speed = along11(sample.nav.v, target.course);
    const double relative_speed = ground_speed - along11(sample.wind, target.course);
    const double flight_path =
        rm11_atan2(sample.wind[2] - sample.nav.v[2], fmax(10., relative_speed));

    // Under a pressure disagreement, measured load can supply a bounded
    // equivalent q*S. Avoid division by a near-zero lift coefficient.
    double lift_pressure_area = air.qS;
    double speed = sample.speed;
    if (sample.measured_vertical_load && lift_coefficient > .18 && sample.wing_fraction > .12) {
        const double inferred = bound(sample.wing_fraction * sample.mass * F11_G / lift_coefficient,
                                      .25 * air.qS, 1.45 * air.qS);
        lift_pressure_area +=
            smooth(sample.wing_fraction, .12, .4) * (inferred - lift_pressure_area);
        speed = sqrt(lift_pressure_area / (7. * sample.density));
    }
    const double equivalent = speed * sqrt((sample.density / 1.225) * (2400. / sample.mass));
    return {vertical, forward, lift_pressure_area, flight_path, equivalent};
}

// 低速制动 / Positive thrust only. Search the increasing-force branch for
// a nose-up attitude that provides braking while preserving rotor lift.
double braking_pitch(const TrimForces& forces, double pressure_area, double braking_force,
                     double initial_pitch)
{
    double best = 0., choice = initial_pitch;
    const double upper = fmax(initial_pitch, fmin(forces.flight_path_rad + .215, .205));
    constexpr unsigned intervals = 24;
    for (unsigned i = 0; i <= intervals; ++i) {
        const double trial =
            initial_pitch + (upper - initial_pitch) * (static_cast<double>(i) / intervals);
        const double cl = bound(.22 + 4. * (trial - forces.flight_path_rad), -.9, 1.2);
        const double available = forces.vertical_n - forces.lift_pressure_area_n * cl;
        if (available < .10 * forces.vertical_n)
            break;
        const double resistance =
            pressure_area * (.04 + .065 * cl * cl + .95 / 14.) + available * rm11_tan(trial);
        if (i > 0u && resistance <= best)
            break;
        if (resistance >= braking_force) {
            if (i > 0u)
                choice +=
                    (trial - choice) * bound((braking_force - best) / (resistance - best), 0., 1.);
            break;
        }
        choice = trial;
        best = resistance;
    }
    return choice;
}

double fixed_axis_pitch(const TrimForces& forces, double fixed_tilt)
{
    // Balance the force normal to a jammed thrust axis. This bounded
    // search only proposes a trim point. Allocation may still reject it.
    double lower = -.16, upper = .21;
    for (unsigned iteration = 0; iteration < 18; ++iteration) {
        const double trial = .5 * (lower + upper);
        const double lift = forces.lift_pressure_area_n *
                            bound(.22 + 4. * (trial - forces.flight_path_rad), -.9, 1.2);
        const double normal = (forces.vertical_n - lift) * rm11_sin(fixed_tilt - trial) -
                              forces.forward_n * rm11_cos(fixed_tilt - trial);
        if (normal > 0.)
            lower = trial;
        else
            upper = trial;
    }
    return .5 * (lower + upper);
}

PitchSolution trim_pitch(const F11Law& state, const F11Sense& sample, const F11Target& target,
                         const AirframeEstimate& air, const TrimForces& forces,
                         AccelerationDemand demand, [[maybe_unused]] const F11Action& action)
{
    const double thrust_support = fmax(0., forces.forward_n) * rm11_tan(air.rpy[1]);
    const double required_cl =
        (forces.vertical_n - thrust_support) / fmax(1000., forces.lift_pressure_area_n);
    const double wing_pitch = forces.flight_path_rad + bound((required_cl - .22) / 4., -.08, .215);
    // Deceleration brings the rotors back into use earlier for roll and yaw.
    const double reload = smooth(-target.acceleration, .05, 1.);
    const double weight = smooth(forces.equivalent_speed_mps, 40., 57. + 3. * reload);
    const double low_speed_fraction = smooth(forces.equivalent_speed_mps, 10., 42.);
    double pitch = (1. - weight) * .072 * low_speed_fraction + weight * wing_pitch;
    if (forces.forward_n < 0.)
        pitch = braking_pitch(forces, air.qS, -sample.mass * demand.forward_mps2, pitch);
    pitch = bound(pitch, -.18, .21);
    const double speed = fabs(along11(sample.nav.v, target.course));
    if (sample.inhibit_unloading && speed < 12. && state.tilt_ref < .01) {
        const double hover =
            bound(-rm11_atan2(sample.mass * demand.forward_mps2, fmax(1000., forces.vertical_n)),
                  -.12, .19);
        pitch += (hover - pitch) * (1. - smooth(speed, 5., 12.));
    }
    double fixed_tilt = 0.;
    if (sample.synchronize) {
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            if (sample.jammed & (1u << i))
                fixed_tilt = sample.feedback.tilt[i];
        pitch = fixed_axis_pitch(forces, fixed_tilt);
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (action.wing.blend > 0.)
        pitch = fmin(pitch, action.wing.pitch_upper);
    // Near an incidence limit the first increment of wing authority
    // may already have been withheld. Protect shared trim in that case too.
    if (action.wing.flow.history.active)
        pitch = bound(pitch, action.wing.flow.pitch_floor_rad, action.wing.flow.pitch_ceiling_rad);
#endif
    return {pitch, weight, fixed_tilt};
}

void schedule_pitch_and_tilt(F11Law& state, const F11Sense& sample, const TrimForces& forces,
                             PitchSolution trim, [[maybe_unused]] const F11Action& action,
                             bool shape_pitch)
{
    const double filtered = state.pitch_ref + .075 * (trim.pitch_rad - state.pitch_ref);
    double pitch_rate = .32;
#if F11_TRACK_PUBLICATION
    // The six-station model loses a long pitch arm with an aft station.
    if (!sample.retain && filtered < state.pitch_ref)
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            if ((sample.unavailable & (1u << i)) && station_x[i] < sample.cg[0])
                pitch_rate = .06;
#endif
    if (!shape_pitch)
        state.pitch_ref = rate_limit(state.pitch_ref, filtered, pitch_rate);
    const double lift = forces.lift_pressure_area_n *
                        bound(.22 + 4. * (trim.pitch_rad - forces.flight_path_rad), -.9, 1.2);
    const double remaining = fmax(0., forces.vertical_n - lift);
    double tilt =
        bound(trim.pitch_rad + rm11_atan2(forces.forward_n, fmax(5., remaining)), 0., F11_HALF_PI);
    if (trim.wing_weight >= 1. && forces.forward_n > 300.)
        tilt = F11_HALF_PI;
    // 短舱前倾受实测机翼承载比例限制。三路动压一致也不能绕过这一上限。
    // Measured load transfer limits nacelle motion even if pressure agrees.
    double ceiling = .55 + smooth(sample.wing_fraction, .20, .90) * (F11_HALF_PI - .55);
    if (sample.inhibit_unloading)
        ceiling = fmin(ceiling, state.tilt_ref);
    tilt = fmin(tilt, ceiling);
    double slew = .34;
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (state.wing.started && action.wing.mode != OT_FALLBACK) {
        tilt = fmin(tilt, action.wing.tilt_ceiling);
        slew = action.wing.tilt_rate;
    }
#endif
    state.tilt_ref = sample.synchronize
                         ? trim.fixed_tilt_rad
                         : bound(rate_limit(state.tilt_ref, tilt, slew), 0., F11_HALF_PI);
}

double collective_thrust(const F11Sense& sample, const AirframeEstimate& air,
                         const TrimForces& forces)
{
    // Use measured tilt here. The newly calculated actuator command has
    // not moved any nacelle at the instant represented by this sample.
    double actual = 0.;
    for (double tilt : sample.feedback.tilt)
        actual += tilt / 6.;
    const double axis = actual - air.rpy[1];
    const double support =
        sample.measured_vertical_load ? sample.wing_fraction * F11_G * sample.mass : air.wing;
    const double vertical = (forces.vertical_n - support) / fmax(.12, rm11_cos(axis));
    const double forward = forces.forward_n / fmax(.10, rm11_sin(axis));
    const double transfer = smooth(axis, .65, 1.38);
    return bound((1. - transfer) * vertical + transfer * forward, 0., 42000.);
}

bool longitudinal(F11Law& state, const F11Sense& sample, const F11Target& target,
                  const AirframeEstimate& air, double climb_accel, F11Action& action,
                  [[maybe_unused]] const F11Flight *flight,
                  [[maybe_unused]] double (&preference)[F11_STATIONS])
{
    const auto demand = acceleration_demand(state, sample, target, climb_accel, action);
    const auto forces = required_forces(sample, target, air, demand);
    const auto trim = trim_pitch(state, sample, target, air, forces, demand, action);
    bool shape_pitch = false;
#if defined(OT_RATE_PID) && OT_RATE_PID
    shape_pitch = flight && flight->attitude_limits.pitch_accel_rad_s2 > 0. &&
                  action.wing.mode != OT_FALLBACK;
    // Keep the actual trimmed target for the common two-axis capture.
    // Applying the legacy filter here would spend the pitch slew twice.
    if (shape_pitch)
        action.attitude_profile.pitch_target_rad = trim.pitch_rad;
#endif
    schedule_pitch_and_tilt(state, sample, forces, trim, action, shape_pitch);

#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && flight->bounded_recovery) {
        // Keep the failed unit at its observed angle. Healthy nacelles
        // approach it from the issued angle, never by an instantaneous jump.
        const unsigned healthy = (sample.jammed & 1u) ? 1u : 0u;
        const double last = flight->previous.tilt[healthy];
        state.tilt_ref = sample.jammed ? rate_limit(last, trim.fixed_tilt_rad, .30) : last;
    }
    if (flight && flight->request.min_projected_support > 0. && action.wing.mode != OT_FALLBACK) {
        const auto vector = opentriplex::prepare_vector_collective(
            sample, *flight, target.course, demand.up_mps2, forces.forward_n, &state.force_trial);
        if (!vector || !state.force_trial.active)
            return false;
        // Keep the unconstrained sum as the request so the signed
        // residual still exposes a propulsion or electrical shortfall.
        action.force_goal = vector->demand_n;
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            preference[i] = vector->preferred_n[i];
    } else
#endif
        action.force_goal = collective_thrust(sample, air, forces);
    action.pitch_ref = state.pitch_ref;
    action.tilt_ref = state.tilt_ref;
    action.demand[0] = action.force_goal;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        action.command.tilt[i] =
            sample.jammed & (1u << i) ? sample.feedback.tilt[i] : state.tilt_ref;
    return true;
}
} // namespace

namespace
{
// 横向链路 / All acceleration demands are in m/s^2 in the tangent frame.
// Bearing is the ground path. Yaw is the direction of the nose.
struct LateralReference {
    double yaw_rad;
    double yaw_rate_rad_s;
    double bank_accel_mps2;
    double vertical_mps2;
    double side_force_mps2;
};

double rotor_crab_angle(const F11Sense& sample, const F11Target& target)
{
    const double crosswind = across11(sample.wind, target.course);
    const double forward = target.speed - along11(sample.wind, target.course);
    const double relative = fmax(16., forward);
    double correction = sample.fixed_heading
                            ? 0.
                            : smooth(target.speed, 15., 35.) * rm11_atan2(-crosswind, relative);

    // A crosswind into the turn can supply some of the required side
    // force. Reduce the crab demand by a bounded fraction in that case.
    const double turn = target.speed * target.course_rate;
    if (turn * crosswind > 0.) {
        const double assist =
            .5 * sample.density * relative * (.40 * 14. + 2.7) * fabs(crosswind) / sample.mass;
        const double keep =
            fmin(.60, .45 * fabs(turn) / (.10 + assist)) * smooth(fabs(turn), .2, .85);
        correction *= 1. - keep;
    }
    return correction;
}

LateralReference rotor_reference(F11Law& state, const F11Sense& sample, const F11Target& target,
                                 const AirframeEstimate& air)
{
    const double course = target.course;
    const double error = xt11(sample.nav.p, target.path_n, target.path_e, course);
    const double drift = across11(sample.nav.v, course);
    double crab = rotor_crab_angle(sample, target);
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (state.wing.started)
        crab = bound(crab, -.18, .18);
    else
#endif
        crab = bound(crab, fmax(-.18, -.64 - course), fmin(.18, .64 - course));
    state.crab = rate_limit(state.crab, crab, .024);

    const double slip = air.rpy[2] - course;
    const double side = air.side / sample.mass + target.acceleration * rm11_sin(slip);
    const double turn = target.speed * target.course_rate;
    const double lateral = bound(turn - .36 * error - 1.1 * drift - side, -1.4, 1.4);
    return {course + state.crab, target.course_rate, lateral, F11_G, side};
}

#if defined(OT_RATE_PID) && OT_RATE_PID
void blend_bank(const OtWingCommand& wing, LateralReference& ref)
{
    // 航向与滚转分开交接。先扣除机身侧向力，再决定需要的坡度。
    // Heading and bank transfer independently. The aerodynamic side
    // force already acts on the aircraft and must be counted only once.
    if (wing.blend > 0.) {
        const double limit = wing.lateral_limit;
        const double bank = bound(wing.track.lateral - ref.side_force_mps2, -limit, limit);
        ref.bank_accel_mps2 += wing.lateral_blend * (bank - ref.bank_accel_mps2);
        // Use the constrained bank while the original route owns the
        // correction. Even a 10% rotor contribution on a selected
        // tangent could otherwise steer back towards the closing edge.
        // The aerodynamic side force was subtracted exactly once above.
        if (wing.corridor.history.held)
            ref.bank_accel_mps2 = bank;
        ref.vertical_mps2 += wing.lateral_blend * (wing.load.vertical_mps2 - F11_G);
    }
}

bool managed_lateral(F11Law& state, const F11Sense& sample, const F11Flight& flight,
                     OtWingCommand& wing, double previous_crab, LateralReference& ref)
{
    if (wing.mode == OT_FALLBACK) {
        // No wing authority. Preserve the fallback's rotor-only command
        // and discard history before a later managed acquisition.
        state.yaw = {};
        ref.yaw_rad = rm11_atan2(rm11_sin(ref.yaw_rad), rm11_cos(ref.yaw_rad));
        const double limit = flight.request.heading_limit;
        if (limit > 0. && limit < 2. * F11_HALF_PI) {
            const double yaw = bound(ref.yaw_rad, -limit, limit);
            const double rate =
                bound(ref.yaw_rate_rad_s, (-limit - yaw) / F11_DT, (limit - yaw) / F11_DT);
            if (yaw != ref.yaw_rad || rate != ref.yaw_rate_rad_s)
                wing.flags |= OT_WIND_LIMIT;
            ref.yaw_rad = yaw;
            ref.yaw_rate_rad_s = rate;
        }
        return true;
    }

    blend_bank(wing, ref);
    const opentriplex::YawDemand demand{.frame = flight.request.frame,
                                        .course_rad = wing.track.course,
                                        .course_rate_rad_s = ref.yaw_rate_rad_s,
                                        .rotor_crab_rad = state.crab,
                                        .rotor_crab_rate_rad_s =
                                            (state.crab - previous_crab) / F11_DT,
                                        .wing_offset_rad = state.wing.yaw_offset,
                                        .wing_rate_rad_s = wing.rate_ff,
                                        .heading_blend = wing.heading_blend,
                                        .heading_limit_rad = flight.request.heading_limit,
                                        .fixed_heading = sample.fixed_heading,
                                        .frame_gap = bool(wing.flags & OT_FRAME_GAP)};
    opentriplex::YawReference heading{};
    if (!opentriplex::yaw_reference(demand, state.yaw, heading))
        return false;
    ref.yaw_rad = heading.yaw_rad;
    ref.yaw_rate_rad_s = heading.rate_rad_s;
    if (heading.heading_limited)
        wing.flags |= OT_WIND_LIMIT;
    return true;
}

bool fallback_rate(F11Law& state, const F11Sense& sample, const F11Action& action,
                   const AirframeEstimate& air, double yaw_rate, double acceleration[3])
{
    // The fault branch keeps the original Euler reference and rate gains.
    const double directional = smooth(sample.speed, 12., 32.);
    const double kp[3] = {10., 10., 1.8 + 1.4 * directional};
    const double heading_gain = (1.08 + 2.72 * directional) / kp[2];
    const double projected = yaw_rate * rm11_cos(air.rpy[1]);
    double error = action.yaw_ref - air.rpy[2];
    if (state.wing.started)
        error = rm11_atan2(rm11_sin(error), rm11_cos(error));
    const double command[3] = {
        3.6 * (state.roll_ref - air.rpy[0]) - yaw_rate * rm11_sin(air.rpy[1]),
        3.6 * (state.pitch_ref - air.rpy[1]) + projected * rm11_sin(air.rpy[0]),
        heading_gain * error + projected * rm11_cos(air.rpy[0])};
    return ot_rate_step(&state.rate, OT_CONVERSION_RATE, command, sample.nav.omega, kp,
                        acceleration);
}
#else
void historical_rate_demand(const F11Law& state, const F11Sense& sample, const F11Action& action,
                            const AirframeEstimate& air, double yaw_rate, double accel[3])
{
    const auto& omega = sample.nav.omega;
    const double directional = smooth(sample.speed, 12., 32.);
    const double projected = yaw_rate * rm11_cos(air.rpy[1]);
    accel[0] =
        36. * (state.roll_ref - air.rpy[0]) - 10. * (omega[0] + yaw_rate * rm11_sin(air.rpy[1]));
    accel[1] =
        36. * (state.pitch_ref - air.rpy[1]) - 10. * (omega[1] - projected * rm11_sin(air.rpy[0]));
    accel[2] = (1.08 + 2.72 * directional) * (action.yaw_ref - air.rpy[2]) -
               (1.8 + 1.4 * directional) * (omega[2] - projected * rm11_cos(air.rpy[0]));
}
#endif

bool attitude(F11Law& state, const F11Sense& sample, const F11Target& target,
              const AirframeEstimate& air, [[maybe_unused]] const F11Flight *flight,
              F11Action& action)
{
    // 1. Build a ground-track reference, then transfer heading and bank.
    [[maybe_unused]] const double previous_crab = state.crab;
    auto ref = rotor_reference(state, sample, target, air);
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && !managed_lateral(state, sample, *flight, action.wing, previous_crab, ref))
        return false;
    action.yaw_rate_rad_s = ref.yaw_rate_rad_s;
#endif
    action.yaw_ref = ref.yaw_rad;
    const double bank = rm11_atan2(ref.bank_accel_mps2, ref.vertical_mps2);
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight) {
        const opentriplex::AttitudeTarget desired{
            .frame = flight->request.frame,
            .mode = action.wing.mode,
            .protection = action.wing.flags,
            .measured_protection = action.wing.measured_protection,
            .observed_roll_rad = air.rpy[0],
            .observed_pitch_rad = air.rpy[1],
            .roll_rad = bound(bank, -.24, .24),
            .pitch_rad = action.attitude_profile.pitch_target_rad,
            .roll_rate_rad_s = action.wing.roll_rate_ff};
        if (!opentriplex::attitude_command(flight->attitude_limits, state.attitude, desired,
                                           action.attitude_profile))
            return false;
        state.attitude = action.attitude_profile.issued;
    }
    if (state.attitude.active) {
        state.roll_ref = state.attitude.roll.angle_rad;
        action.pitch_ref = state.pitch_ref = state.attitude.pitch.angle_rad;
    } else
#endif
        state.roll_ref = rate_limit(state.roll_ref, bank, .30);
    action.roll_ref = state.roll_ref;

    // 2. Convert the attitude request to angular acceleration.
    double accel[3]{};
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && action.wing.mode != OT_FALLBACK) {
        const auto reference = opentriplex::rate_reference(flight->request, action);
        if (!opentriplex::body_rate_control(sample, reference, flight->rate_schedule,
                                            state.rate_history, state.rate, action.rates))
            return false;
        state.rate_history = action.rates.schedule.issued;
        for (unsigned i = 0; i < 3u; ++i)
            action.demand[i + 1u] = action.rates.axis[i].demand_nm;
        return true;
    }
    state.rate_history = {};
    if (!fallback_rate(state, sample, action, air, ref.yaw_rate_rad_s, accel))
        return false;
#else
    historical_rate_demand(state, sample, action, air, ref.yaw_rate_rad_s, accel);
#endif

    // 3. Apply rigid-body coupling exactly once before allocation.
    const auto& omega = sample.nav.omega;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned j = (i + 1) % 3, k = (i + 2) % 3;
        action.demand[i + 1] =
            inertia[i] * accel[i] + (inertia[k] - inertia[j]) * omega[j] * omega[k];
    }
    return true;
}
} // namespace
static bool allocate(const F11Sense *m, const AirframeEstimate *e, const F11Effort *request,
                     const F11Flight *flight, F11Action *y,
                     [[maybe_unused]] const double (&preference)[F11_STATIONS])
{
    F11Problem p = {};
    double qs = e->qS, k = .5 / fmax(8., m->speed);
    const double *om = m->nav.omega, *cg = m->cg;
    double bias[3] = {
        qs * 10. * (-.06 * e->beta - .35 * om[0] * 10. * k) + cg[1] * e->up + cg[2] * e->side,
        qs * 1.4 * (-.38 * e->alpha - 7. * om[1] * 1.4 * k) - cg[2] * e->along - cg[0] * e->up,
        qs * 10. * (.12 * e->beta - .22 * om[2] * 10. * k) + cg[1] * e->along - cg[0] * e->side};
    p.target[0] = y->demand[0];
    for (unsigned j = 0; j < 3; j++)
        p.target[j + 1] = y->demand[j + 1] - bias[j];
    opentriplex::populate_effectors(*m, qs, p);
    for (unsigned j = 0; j < F11_STATIONS; j++) {
        p.preference[j] = bound(y->force_goal / 6., 0., p.hi[j]);
#if F11_TRACK_PUBLICATION
        /* Re-center the regularizer on sampled thrust under a loss of
         * supply or a station. The original bounds and QR checks still
         * apply. A disconnected station's preference is exactly zero. */
        if (m->supply_lost || m->unavailable)
            p.preference[j] = bound(m->feedback.thrust[j], 0., p.hi[j]);
#endif
    }
    if (m->retain) {
        double lo, hi;
        if (!f11_collective(&p, &lo, &hi) || p.target[0] < lo)
            return false;
        for (unsigned j = 0; j < 6; j++)
            p.preference[j] = bound(m->feedback.thrust[j], 0., p.hi[j]);
        /* Penalize rapid changes about measured thrust. Keep a small
         * interior guard against changes of LP vertex across noisy lanes. */
        hi -= .008 * (hi - lo);
        if (p.target[0] > hi) {
            y->withheld = p.target[0] - hi;
            p.target[0] = y->force_goal = y->demand[0] = hi;
        }
    }
    if (request) {
        /* Intersect the existing box with each local slew bound. A failed
         * station is forced off immediately. Saturating the final solution
         * instead would invalidate both the optimum and the residual. */
        for (unsigned j = 0; j < 6; j++) {
            if (request->step > 0. && !(m->unavailable & (1u << j))) {
                double last = request->previous[j];
                if (!valid(last, 0., 7000.))
                    return false;
                p.lo[j] = fmax(p.lo[j], last - request->step);
                p.hi[j] = fmin(p.hi[j], last + request->step);
            }
            p.preference[j] = bound(m->feedback.thrust[j], 0., p.hi[j]);
        }
        for (unsigned i = 0; i < 4; i++) {
            double divisor = request->divisor[i];
            if (!valid(divisor, .1, 1000.))
                return false;
            p.target[i] /= divisor;
            for (unsigned j = 0; j < F11_EFFECTORS; j++)
                p.b[i][j] /= divisor;
        }
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && (y->wing.mode != OT_FALLBACK || flight->bounded_recovery)) {
        if (flight->request.min_projected_support > 0.)
            for (unsigned i = 0; i < F11_STATIONS; ++i)
                p.preference[i] = preference[i];
        const auto& split = flight->cruise_split;
        if (!wing::valid_cruise_split(split))
            return false;
        // Change only the regularization centre, before solving the box.
        // The loss of a high-arm station creates less yaw at lower thrust.
        // The four other motors still need enough travel after their own loss.
        if (split.outer > 0. && y->wing.mode == OT_WING) {
            const bool paused = y->moment_hold || flight->request.envelope.hold ||
                                flight->request.repeated_feedback ||
                                (y->wing.flags & (OT_FLOW_LIMIT | OT_FLOW_CAUTION | OT_TILT_LAG |
                                                 OT_READBACK_HOLD | OT_ALLOCATION_LIMIT |
                                                 OT_ROTOR_SHORTFALL | OT_LIFT_FORECAST |
                                                 OT_RETURN_LATCH | OT_TRANSFER_PAUSED));
            double least = F11_HALF_PI;
            for (double angle : m->feedback.tilt)
                least = fmin(least, angle);
            const double weight = smooth(least, 1.46, 1.56) * smooth(y->wing.blend, .5, 1.);
            const double share[] = {split.outer, split.middle, split.inner};
            for (unsigned i = 0; i < F11_STATIONS; ++i) {
                const double desired = .5 * y->force_goal * share[i % 3u];
                if (paused)
                    p.preference[i] = flight->previous.thrust[i];
                else
                    p.preference[i] += weight * (desired - p.preference[i]);
            }
        }
        if (!f11_constrain(m, flight, &p))
            return false;
    }
#else
    (void)flight;
#endif
    double x[F11_EFFECTORS];
    bool solved = false;
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && flight->schedule_allocation) {
        y->surface_priority = y->moment_hold ? 0. : f11_surface_priority(*m, y->wing);
        solved = f11_allocate_scheduled(&p, y->surface_priority, x, y->residual, &y->iterations);
    } else
#endif
        solved = f11_allocate(&p, x, y->residual, &y->iterations);
    if (!solved)
        return false;
    for (unsigned i = 0; i < 6; i++)
        y->command.thrust[i] = x[i];
    for (unsigned i = 0; i < 4; i++)
        y->command.surface[i] = x[i + 6];
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && !opentriplex::rebalance_allocation(p, *m, *flight, *y))
        return false;
#endif
    for (unsigned i = 0; i < 4; i++) {
        /* Keep the original alarm thresholds in physical units. */
        if (request)
            y->residual[i] *= request->divisor[i];
        if (fabs(y->residual[i]) > (i == 3 ? 50. : 150.))
            y->limited |= 1u << i;
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && (y->wing.mode != OT_FALLBACK || flight->bounded_recovery))
        y->slew_mask = f11_slew_mask(m, flight, &y->command);
#endif
    return f11_bounds(&y->command);
}

#if defined(OT_RATE_PID) && OT_RATE_PID
namespace
{
// 每次从同一份已提交状态开始。首轮指令从未发送，第二轮也不累加首轮积分。
// The first allocation may expose a shortage that was not present in
// the readback. In that case repeat only the managed law, never the route,
// filter clock or actuator transport. No control state is committed here.
bool managed_candidate(const F11Law& before, const F11Sense& sample, const AirframeEstimate& air,
                       const F11Target& reference, const F11Flight& flight,
                       wing::AllocationHold hold, F11Law& next, F11Action& result)
{
    next = before;
    result = {};
    F11Target local = reference;
    double preference[F11_STATIONS]{};
    if (!managed_reference(&next, &sample, &air, &flight, &local, &result, hold))
        return false;
    result.moment_hold = next.moment_hold = hold == wing::AllocationHold::Moments;
    ot_rate_frame(&next.rate, flight.request.frame);
    if (!longitudinal(next, sample, local, air, flight.climb_accel, result, &flight, preference) ||
        !attitude(next, sample, local, air, &flight, result) ||
        !allocate(&sample, &air, nullptr, &flight, &result, preference) ||
        !opentriplex::schedule_allocated_tilt(sample, flight, result) ||
        !opentriplex::evaluate_moments(sample, flight, result))
        return false;
    next.tilt_ref = result.tilt_ref;
    return true;
}

bool managed_control(const F11Law& before, const F11Sense& sample, const AirframeEstimate& air,
                     const F11Target& reference, const F11Flight& flight, F11Law& next,
                     F11Action& result)
{
    using Hold = wing::AllocationHold;
    const auto initial = flight.defer_moments ? Hold::Moments : Hold::None;
    if (flight.defer_moments > 1u || (flight.defer_moments && flight.moment_floor.roll_nm == 0.) ||
        !managed_candidate(before, sample, air, reference, flight, initial, next, result))
        return false;

    const bool outbound =
        flight.request.intent == OT_OUTBOUND || flight.request.intent == OT_CRUISE;
    const auto& old = before.wing;
    const auto& candidate = next.wing;
    if (!flight.defer_moments && outbound && !candidate.returning &&
        !opentriplex::moment_short(result.moments) &&
        opentriplex::vector_limited(result.thrust_vector)) {
        // A partial tilt with enough remaining support interrupts the
        // acquisition dwell. A true deficit also counts towards return.
        const bool shortfall = result.thrust_vector.flags & OT_VECTOR_SHORT;
        const bool advancing = (candidate.mode != OT_WING && candidate.stable) ||
                               candidate.blend > old.blend ||
                               candidate.lateral_blend > old.lateral_blend ||
                               candidate.heading_blend > old.heading_blend ||
                               (candidate.mode == OT_WING && old.mode != OT_WING);
        if (shortfall || advancing) {
            const Hold reason = shortfall ? Hold::Support : Hold::Tilt;
            if (!managed_candidate(before, sample, air, reference, flight, reason, next, result))
                return false;
            if (candidate.blend > old.blend || candidate.lateral_blend > old.lateral_blend ||
                candidate.heading_blend > old.heading_blend ||
                (candidate.mode == OT_WING && old.mode != OT_WING) ||
                (candidate.mode != OT_WING && candidate.stable))
                return false;
        }
    }
    // The first allocation or the support-only retry can run out of
    // steering before it runs out of lift. Never retry a returning lane
    // in the outbound mode. All retries start at the same committed state.
    if (!flight.defer_moments && outbound && !candidate.returning &&
        opentriplex::moment_short(result.moments)) {
        if (!managed_candidate(before, sample, air, reference, flight, Hold::Moments, next, result))
            return false;
    }
    const bool wait = !flight.request.carried_feedback &&
                      (flight.request.repeated_feedback || flight.request.await_readback_pair);
    if ((result.moment_hold || (outbound && wait && candidate.mode != OT_FALLBACK)) &&
        opentriplex::advances_transfer(old, result.wing, flight.previous.tilt[0],
                                       result.command.tilt[0]))
        return false;
    if (result.moment_hold && candidate.mode != OT_WING && candidate.stable)
        return false;
    opentriplex::confirm_rotor_release(old, next.wing, result);
    return f11_publication_ok(&sample, &flight, &result);
}
} // namespace
#endif

#if defined(OT_RATE_PID) && OT_RATE_PID
opentriplex::TrimTargets opentriplex::attitude_targets(const F11Sense& sample, F11Law prior,
                                                       const F11Target& target, double climb_accel,
                                                       const F11Action& branch) noexcept
{
    AirframeEstimate air{};
    atmosphere(&sample, &air);
    const auto demand = acceleration_demand(prior, sample, target, climb_accel, branch);
    const auto forces = required_forces(sample, target, air, demand);
    const auto trim = trim_pitch(prior, sample, target, air, forces, demand, branch);
    auto ref = rotor_reference(prior, sample, target, air);
    blend_bank(branch.wing, ref);
    const auto roll = rm11_atan2(ref.bank_accel_mps2, ref.vertical_mps2);
    return {bound(roll, -.24, .24), trim.pitch_rad};
}
#endif

bool f11_control(F11Law *state, const F11Sense *m, const F11Target *target, F11Action *out)
{
    return f11_control_profile(state, m, target, 0., out);
}
static bool control(F11Law *state, const F11Sense *m, const F11Target *target, double climb_accel,
                    const F11Effort *request, const F11Flight *flight, F11Action *out)
{
    if (!out || !valid(climb_accel, -.5, .5) || !inputs(state, m, target, flight != NULL))
        return false;
    AirframeEstimate e;
    atmosphere(m, &e);
    if (fabs(e.rpy[0]) > .44 || fabs(e.rpy[1]) > .44 || (!flight && fabs(e.rpy[2]) > .8))
        return false;
    F11Law next = *state;
    F11Action result = {};
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight) {
        if (request || !managed_control(*state, *m, e, *target, *flight, next, result))
            return false;
    } else if (next.wing.started)
        return false;
#endif
    if (!flight) {
        double preference[F11_STATIONS]{};
        if (request) {
            if (m->retain || m->jammed || m->synchronize || !valid(request->step, 0., 7000.) ||
                !valid(request->demand[0], 0., 42000.))
                return false;
            /* The straight-line profile integrators are frozen. This experiment
         * never blends the new wrench back into normal path tracking. */
            next.pitch_ref = next.roll_ref = next.tilt_ref = next.crab = 0.;
#if defined(OT_RATE_PID) && OT_RATE_PID
            next.rate = OtRate{};
#endif
            for (unsigned i = 0; i < 4; i++) {
                if (!valid(request->demand[i], -1.e6, 1.e6))
                    return false;
                result.demand[i] = request->demand[i];
            }
            result.force_goal = request->demand[0];
        } else {
            if (!longitudinal(next, *m, *target, e, climb_accel, result, flight, preference) ||
                !attitude(next, *m, *target, e, flight, result))
                return false;
        }
        if (!allocate(m, &e, request, flight, &result, preference))
            return false;
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (!request) {
        F11RateBudget provisional{};
        if (!opentriplex::close_rate_integral(next.rate, result.residual, result.moments,
                                              provisional))
            return false;
    }
#endif
    if (result.withheld > 0.)
        next.height_i = fmin(next.height_i, state->height_i);
    if (next.steps < UINT32_MAX)
        next.steps++;
    for (unsigned i = 0; i < 4; i++) {
        next.last[i] = result.demand[i];
        next.residual[i] = result.residual[i];
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && next.force_trial.active) {
        next.force_trial.proposed = {next.speed_i, next.height_i, next.wing.power_i,
                                     next.wing.balance_i};
        OtForceReport provisional{};
        if (!opentriplex::apply_force_feedback(next, *m, flight->previous, flight->thrust_limits,
                                               result.command, provisional))
            return false;
    }
#endif
    *state = next;
    *out = result;
    return true;
}
bool f11_control_profile(F11Law *state, const F11Sense *m, const F11Target *target,
                         double climb_accel, F11Action *out)
{
    return control(state, m, target, climb_accel, NULL, NULL, out);
}
bool f11_control_effort(F11Law *state, const F11Sense *m, const F11Target *target,
                        const F11Effort *request, F11Action *out)
{
    return request && control(state, m, target, 0., request, NULL, out);
}
#if defined(OT_RATE_PID) && OT_RATE_PID
bool f11_fly(F11Law *state, const F11Sense *sense, const F11Target *target, const F11Flight *flight,
             F11Action *out)
{
    return flight && control(state, sense, target, flight->climb_accel, NULL, flight, out);
}
#endif
