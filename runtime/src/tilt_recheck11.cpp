/* SPDX-License-Identifier: GPL-3.0-or-later
 * Reconstruct the requested effort from staged commands, outside the
 * allocator. This second calculation still shares physics and constants.
 * A jointly changed demand and command is outside the comparison. */
#include "tilt_internal.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "BalanceDirector.hpp"
#include "CommandFeedback.hpp"
#endif

static void moment(const double arm[3], const double force[3], double out[3])
{
    out[0] += arm[1] * force[2] - arm[2] * force[1];
    out[1] += arm[2] * force[0] - arm[0] * force[2];
    out[2] += arm[0] * force[1] - arm[1] * force[0];
}
// Compute the force and reaction of one station. This path is independent
// of the allocation matrix and the surface compensation equations.
static void motor_effect(const F11Sense& sample, unsigned j, double thrust, double effort[4])
{
    const double tilt = sample.feedback.tilt[j];
    const double force[3] = {thrust * rm11_sin(tilt), 0., -thrust * rm11_cos(tilt)};
    const double arm[3] = {station_x[j] - sample.cg[0], station_y[j] - sample.cg[1], -sample.cg[2]};
    effort[0] += thrust;
    moment(arm, force, effort + 1);
    for (unsigned k = 0; k < 3; ++k)
        effort[k + 1] -= force[k] * reaction[j];
}

#if defined(OT_RATE_PID) && OT_RATE_PID
std::optional<opentriplex::ControlEffort>
opentriplex::effort_change(const F11Sense& m, const F11Actuators& original,
                           const F11Actuators& command) noexcept
{
    if (!f11_bounds(&original) || !f11_bounds(&command) || !f11_bounds(&m.feedback) ||
        !valid(m.density, .7, 1.5) || !valid(m.speed, 0., 100.))
        return std::nullopt;
    ControlEffort change{};
    double surfaces[F11_SURFACES]{};
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        motor_effect(m, j, command.thrust[j] - original.thrust[j], change.data());
    for (unsigned j = 0; j < F11_SURFACES; ++j)
        surfaces[j] = command.surface[j] - original.surface[j];
    // Aerodynamic trim and gyroscopic terms cancel at a frozen sample.
    const double qs = 7. * m.density * m.speed * m.speed;
    change[1] += 10. * qs * .08 * (surfaces[0] - surfaces[1]);
    change[2] += 1.4 * qs * .22 * (surfaces[2] + surfaces[3]);
    change[3] += 10. * qs * .06 * (surfaces[2] - surfaces[3]);
    for (double delta : change)
        if (!isfinite(delta))
            return std::nullopt;
    return change;
}

bool opentriplex::equivalent_efforts(const F11Sense& sample, const F11Actuators& original,
                                     const F11Actuators& command) noexcept
{
    const auto change = effort_change(sample, original, command);
    if (!change)
        return false;
    for (double delta : *change)
        if (!(fabs(delta) <= 1.e-7))
            return false;
    return true;
}
#endif

static void aerodynamic_effect(const F11Sense *m, const F11Actuators *cmd, double effort[4])
{
    const double *d = cmd->surface, *rate = m->nav.omega;
    double relative[3], air[3];
    for (unsigned j = 0; j < 3; j++)
        relative[j] = m->nav.v[j] - m->wind[j];
    rotate11(m->nav.q, relative, true, air);
    double qS = 7. * m->density * m->speed * m->speed;
    double alpha = rm11_atan2(air[2], fmax(1., air[0]));
    double beta = rm11_atan2(air[1], fmax(1., rm11_hypot(air[0], air[2])));
    double cl = bound(.22 + 4. * alpha, -.9, 1.2), cd = .04 + .065 * cl * cl;
    double ca = rm11_cos(alpha), sa = rm11_sin(alpha), u2 = 2. * fmax(8., m->speed);
    double drag = m->density * .5 * rm11_hypot(m->speed, air[2]);
    double xyz[3] = {qS * (cl * sa - cd * ca) - .95 * drag * air[0],
                     -.40 * qS * beta - 2.7 * drag * air[1],
                     -qS * (cl * ca + cd * sa) - 2.5 * drag * air[2]};
    double reference[3] = {-m->cg[0], -m->cg[1], -m->cg[2]};
    moment(reference, xyz, effort + 1);
    effort[1] += 10. * qS * (.08 * (d[0] - d[1]) - .06 * beta - 3.5 * rate[0] / u2);
    effort[2] += 1.4 * qS * (.22 * (d[2] + d[3]) - .38 * alpha - 9.8 * rate[1] / u2);
    effort[3] += 10. * qS * (.06 * (d[2] - d[3]) + .12 * beta - 2.2 * rate[2] / u2);
}

#if defined(OT_RATE_PID) && OT_RATE_PID
std::optional<opentriplex::ControlEffort>
opentriplex::issued_effort(const F11Sense& m, const F11Actuators& command) noexcept
{
    if (!f11_bounds(&command) || !f11_bounds(&m.feedback) || !valid(m.density, .7, 1.5) ||
        !valid(m.speed, 0., 100.))
        return std::nullopt;
    double norm = 0.;
    for (double q : m.nav.q)
        norm += q * q;
    if (!valid(norm, .9999, 1.0001))
        return std::nullopt;
    for (unsigned i = 0; i < 3; ++i)
        if (!valid(m.cg[i], -.35, .35) || !valid(m.nav.v[i], -100., 100.) ||
            !valid(m.wind[i], -30., 30.) || !valid(m.nav.omega[i], -2., 2.))
            return std::nullopt;

    ControlEffort result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        motor_effect(m, i, command.thrust[i], result.data());
    aerodynamic_effect(&m, &command, result.data());
    for (double value : result)
        if (!isfinite(value))
            return std::nullopt;
    return result;
}
#endif

bool f11_recheck(const F11Sense *m, const F11Action *y)
{
    if (!m || !y || !f11_bounds(&y->command) || !f11_bounds(&m->feedback) ||
        !valid(m->winding, m->supply_lost ? .20 : 0., .70) || !valid(m->density, .7, 1.5) ||
        !valid(m->speed, 0., 100.) || !valid(y->withheld, 0., 42000.) ||
        (!m->retain && y->withheld > 0.) || !valid(y->tilt_ref, 0., F11_HALF_PI) ||
        !y->iterations || y->iterations > 64 || m->layout > 1 || m->supply_lost > 15 ||
        m->unavailable > 63u || m->jammed > 63u || m->locked_surface > 15u)
        return false;
    const F11Actuators *cmd = &y->command;
    double effort[4] = {};
    for (unsigned j = 0; j < 6; j++) {
        double t = cmd->thrust[j], a = m->feedback.tilt[j];
        if (t > f11_cap_at(m->layout, m->supply_lost, j, m->winding))
            return false;
        if ((m->unavailable & (1u << j)) && t != 0.)
            return false;
        if (cmd->tilt[j] != ((m->jammed & (1u << j)) ? a : y->tilt_ref))
            return false;
        motor_effect(*m, j, t, effort);
    }
    for (unsigned j = 0; j < 4; j++)
        if ((m->locked_surface & (1u << j)) && cmd->surface[j] != m->feedback.surface[j])
            return false;
    aerodynamic_effect(m, cmd, effort);
    unsigned limits = 0;
    for (unsigned j = 0; j < 4; j++) {
        double residual = y->demand[j] - effort[j];
        if (!(fabs(residual - y->residual[j]) <= 1.e-5))
            return false;
        if (fabs(y->residual[j]) > (j == 3 ? 50. : 150.))
            limits |= 1u << j;
    }
    return y->limited == limits && y->force_goal == y->demand[0];
}
