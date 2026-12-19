/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic, local path-tracking transition. Only measured/estimated
 * variables and a reference enter this law. No fault-injection interface. */
#include "tilt_internal.h"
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
                              const F11Flight *flight, F11Target *r, F11Action *y)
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
    if (!ot_wing_step(&s->wing, &x, &y->wing))
        return false;
    if (!x.degraded)
        s->tilt_ref = x.tilt_command;
    const OtTrack *t = &y->wing.track;
    r->course = t->course;
    r->course_rate = bound(r->speed * t->curvature, -.09, .09);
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
    if (wing.blend > 0.) {
        rotor_weight = 1. - wing.blend;
        forward += wing.blend * (wing.thrust_accel - forward);
        up += wing.blend * (wing.vertical_accel - up);
        state.speed_i *= 1. - wing.blend * F11_DT / 2.;
        state.height_i *= 1. - wing.blend * F11_DT / 2.;
    }
#endif
    // A previous shortfall prevents further integral growth on both axes.
    if (fabs(state.residual[0]) < 150.) {
        if (fabs(speed_error) < 1.6 && fabs(forward) < 2.1)
            state.speed_i =
                bound(state.speed_i + rotor_weight * .12 * F11_DT * speed_error, -.75, .75);
        if (fabs(height_error) < 1.5 && fabs(up) < 2.)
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
#endif
    return {pitch, weight, fixed_tilt};
}

void schedule_pitch_and_tilt(F11Law& state, const F11Sense& sample, const TrimForces& forces,
                             PitchSolution trim, [[maybe_unused]] const F11Action& action)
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

void longitudinal(F11Law& state, const F11Sense& sample, const F11Target& target,
                  const AirframeEstimate& air, double climb_accel, F11Action& action)
{
    const auto demand = acceleration_demand(state, sample, target, climb_accel, action);
    const auto forces = required_forces(sample, target, air, demand);
    const auto trim = trim_pitch(state, sample, target, air, forces, demand, action);
    schedule_pitch_and_tilt(state, sample, forces, trim, action);

    action.force_goal = collective_thrust(sample, air, forces);
    action.pitch_ref = state.pitch_ref;
    action.tilt_ref = state.tilt_ref;
    action.demand[0] = action.force_goal;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        action.command.tilt[i] =
            sample.jammed & (1u << i) ? sample.feedback.tilt[i] : state.tilt_ref;
}
} // namespace

static bool attitude(F11Law *s, const F11Sense *m, const F11Target *r, const AirframeEstimate *e,
                     const F11Flight *flight, F11Action *y)
{
    const double *om = m->nav.omega;
    /* Signed cross-track coordinates in the tangent frame. The feed-forward
     * acceleration follows the planned course, not the sensed yaw. */
    double error = xt11(m->nav.p, r->path_n, r->path_e, r->course);
    double drift = across11(m->nav.v, r->course);
    double wind_perp = across11(m->wind, r->course);
    double relative = r->speed - along11(m->wind, r->course);
    /* Keep ground course and body yaw distinct. The correction is bounded
     * and fades out in hover. Use the same 1.4 m/s^2 bank-authority limit. */
    double goal = m->fixed_heading
                      ? 0.
                      : smooth(r->speed, 15., 35.) * rm11_atan2(-wind_perp, fmax(16., relative));
    /* A crosswind toward the center of the turn can carry part of the
     * required lateral acceleration. Estimate that side force for a
     * track-aligned fuselage and limit the resulting intentional sideslip. */
    double curvature = r->speed * r->course_rate;
    if (curvature * wind_perp > 0.) {
        double air = fmax(16., relative);
        double assist = .5 * m->density * air * (.40 * 14. + 2.7) * fabs(wind_perp) / m->mass;
        double keep =
            fmin(.60, .45 * fabs(curvature) / (.10 + assist)) * smooth(fabs(curvature), .2, .85);
        goal *= 1. - keep;
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (s->wing.started)
        goal = bound(goal, -.18, .18);
    else
#endif
        goal = bound(goal, fmax(-.18, -.64 - r->course), fmin(.18, .64 - r->course));
    s->crab = rate_limit(s->crab, goal, .024);
    y->yaw_ref = r->course + s->crab;
    double slip = e->rpy[2] - r->course;
    double side = e->side / m->mass + r->acceleration * rm11_sin(slip);
    double lateral = bound(r->speed * r->course_rate - .36 * error - 1.1 * drift - side, -1.4, 1.4);
    double yaw_dot = r->course_rate;
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (y->wing.blend > 0.) {
        const double blend = y->wing.heading_blend;
        double correction = m->fixed_heading ? 0. : s->wing.yaw_offset;
        y->yaw_ref += blend * (correction - s->crab);
        /* Subtract estimated lateral body force before requesting bank.
         * The ground curvature and wind triangle already enter guidance. */
        double limit = y->wing.lateral_limit;
        double fixed = bound(y->wing.track.lateral - side, -limit, limit);
        lateral += y->wing.lateral_blend * (fixed - lateral);
        yaw_dot += blend * (y->wing.rate_ff - yaw_dot);
    }
    if (s->wing.started)
        y->yaw_ref = rm11_atan2(rm11_sin(y->yaw_ref), rm11_cos(y->yaw_ref));
    if (flight && flight->request.heading_limit > 0.) {
        double limit = flight->request.heading_limit;
        if (fabs(y->yaw_ref) > limit) {
            y->wing.flags |= OT_WIND_LIMIT;
            y->yaw_ref = bound(y->yaw_ref, -limit, limit);
            if (yaw_dot * y->yaw_ref > 0.)
                yaw_dot = 0.;
        }
    }
#else
    (void)flight;
#endif
    s->roll_ref = rate_limit(s->roll_ref, rm11_atan2(lateral, F11_G), .30);
    y->roll_ref = s->roll_ref;
    double directional = smooth(m->speed, 12., 32.);
    double rate = yaw_dot * rm11_cos(e->rpy[1]);
#if defined(OT_RATE_PID) && OT_RATE_PID
    /* Factor the original course-rate feed-forward and scheduled attitude
     * term into FRD rate targets. Keep inertial coupling outside the PID. */
    const double kp[3] = {10., 10., 1.8 + 1.4 * directional};
    double heading_error = y->yaw_ref - e->rpy[2];
    if (s->wing.started)
        heading_error = rm11_atan2(rm11_sin(heading_error), rm11_cos(heading_error));
    double command[3] = {3.6 * (s->roll_ref - e->rpy[0]) - yaw_dot * rm11_sin(e->rpy[1]),
                         3.6 * (s->pitch_ref - e->rpy[1]) + rate * rm11_sin(e->rpy[0]),
                         (1.08 + 2.72 * directional) / kp[2] * heading_error +
                             rate * rm11_cos(e->rpy[0])};
    if (flight && y->wing.mode != OT_FALLBACK) {
        OtAttitudeInput goal_attitude = {.roll = s->roll_ref,
                                         .pitch = s->pitch_ref,
                                         .yaw = y->yaw_ref,
                                         .yaw_rate = yaw_dot,
                                         .heading_gain = (1.08 + 2.72 * directional) / kp[2]};
        for (unsigned j = 0; j < 4; ++j)
            goal_attitude.q[j] = m->nav.q[j];
        OtAttitude geometric;
        if (!ot_attitude(&goal_attitude, &geometric))
            return false;
        for (unsigned j = 0; j < 3; ++j)
            command[j] = geometric.body_rate[j];
    }
    double accel[3];
    if (!ot_rate_step(&s->rate, OT_CONVERSION_RATE, command, om, kp, accel))
        return false;
#else
    double accel[3] = {
        36. * (s->roll_ref - e->rpy[0]) - 10. * (om[0] + r->course_rate * rm11_sin(e->rpy[1])),
        36. * (s->pitch_ref - e->rpy[1]) - 10. * (om[1] - rate * rm11_sin(e->rpy[0])),
        -(1.08 + 2.72 * directional) * (e->rpy[2] - y->yaw_ref) -
            (1.8 + 1.4 * directional) * (om[2] - rate * rm11_cos(e->rpy[0]))};
#endif
    for (unsigned i = 0; i < 3; i++) {
        unsigned j = (i + 1) % 3, k = (i + 2) % 3;
        y->demand[i + 1] = inertia[i] * accel[i] + (inertia[k] - inertia[j]) * om[j] * om[k];
    }
    return true;
}
static bool allocate(const F11Sense *m, const AirframeEstimate *e, const F11Effort *request,
                     const F11Flight *flight, F11Action *y)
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
    for (unsigned j = 0; j < 6; j++) {
        double angle = m->feedback.tilt[j], sn = rm11_sin(angle), cs = rm11_cos(angle);
        double arm = station_y[j] - cg[1];
        p.b[0][j] = 1.;
        p.b[1][j] = -arm * cs - reaction[j] * sn;
        p.b[2][j] = (station_x[j] - cg[0]) * cs - cg[2] * sn;
        p.b[3][j] = -arm * sn + reaction[j] * cs;
        p.hi[j] =
            m->unavailable & (1u << j) ? 0. : f11_cap_at(m->layout, m->supply_lost, j, m->winding);
        p.preference[j] = bound(y->force_goal / 6., 0., p.hi[j]);
#if F11_TRACK_PUBLICATION
        /* Re-center the regularizer on sampled thrust under a loss of
         * supply or a station. The original bounds and QR checks still
         * apply. A disconnected station's preference is exactly zero. */
        if (m->supply_lost || m->unavailable)
            p.preference[j] = bound(m->feedback.thrust[j], 0., p.hi[j]);
#endif
    }
    p.b[1][6] = .8 * qs;
    p.b[1][7] = -.8 * qs;
    p.b[2][8] = p.b[2][9] = .308 * qs;
    p.b[3][8] = .6 * qs;
    p.b[3][9] = -.6 * qs;
    for (unsigned j = 0; j < 4; j++) {
        p.lo[6 + j] = -.6;
        p.hi[6 + j] = .6;
        if (m->locked_surface & (1u << j))
            p.lo[6 + j] = p.hi[6 + j] = m->feedback.surface[j];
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
    if (flight && y->wing.mode != OT_FALLBACK && !f11_constrain(m, flight, &p))
        return false;
#else
    (void)flight;
#endif
    double x[F11_EFFECTORS];
    if (!f11_allocate(&p, x, y->residual, &y->iterations))
        return false;
    for (unsigned i = 0; i < 6; i++)
        y->command.thrust[i] = x[i];
    for (unsigned i = 0; i < 4; i++) {
        y->command.surface[i] = x[i + 6];
        /* Keep the original alarm thresholds in physical units. */
        if (request)
            y->residual[i] *= request->divisor[i];
        if (fabs(y->residual[i]) > (i == 3 ? 50. : 150.))
            y->limited |= 1u << i;
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && y->wing.mode != OT_FALLBACK)
        y->slew_mask = f11_slew_mask(m, flight, &y->command);
#endif
    return f11_bounds(&y->command);
}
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
    F11Target local = *target;
    if (flight) {
        if (request || !managed_reference(&next, m, &e, flight, &local, &result))
            return false;
        ot_rate_frame(&next.rate, flight->request.frame);
        target = &local;
    } else if (next.wing.started)
        return false;
#endif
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
        longitudinal(next, *m, *target, e, climb_accel, result);
        if (!attitude(&next, m, target, &e, flight, &result))
            return false;
    }
    if (!allocate(m, &e, request, flight, &result))
        return false;
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (flight && !f11_publication_ok(m, flight, &result))
        return false;
    if (!request) {
        double shortfall[3];
        for (unsigned i = 0; i < 3; ++i)
            shortfall[i] = result.residual[i + 1] / inertia[i];
        if (!ot_rate_feedback(&next.rate, shortfall))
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
