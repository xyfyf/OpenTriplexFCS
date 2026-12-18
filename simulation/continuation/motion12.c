/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "motion12.h"
#include "tilt_internal.h"

const char *c12_status(C12Status status)
{
    switch (status) {
    case C12_INVALID: return "INVALID";
    case C12_RUNNING: return "RUNNING";
    case C12_GROUND: return "GROUND";
    case C12_NUMERIC: return "NUMERIC";
    case C12_HORIZON: return "HORIZON";
    }
    return "UNKNOWN";
}

/* M11's path-independent post-integration checks, evaluated at sample
 * boundaries. The assumed plane is a separate event. There is no path
 * generator or target altitude after the mission has stopped. */
static bool observe(C12Run *r, const F11World *world)
{
    F11Loads loads;
    if (!f11_loads(&r->plant, world, &loads)) return false;
    const O10Truth *x = &r->plant.body;
    double angles[3];
    euler11(x->q, angles);
    for (unsigned j = 0; j < 3; ++j) {
        if (!isfinite(x->specific_force[j]) || !isfinite(angles[j])) return false;
    }
    if (!isfinite(loads.alpha) || !isfinite(loads.pressure)) return false;
    r->roll = angles[0];
    r->pitch = angles[1];
    r->yaw = angles[2];
    r->alpha = loads.alpha;
    r->pressure = loads.pressure;
    unsigned mask = 0;
    if (fabs(r->roll) > .40) mask |= C12_ROLL;
    if (fabs(r->pitch) > .40) mask |= C12_PITCH;
    if (fabs(r->yaw) > .70) mask |= C12_YAW;
    if (r->pressure > 225. && fabs(r->alpha) > .265) mask |= C12_ALPHA;
    if (fabs(x->v[2]) > 5.) mask |= C12_DOWN_SPEED;
    r->limit_mask = mask;
    if (mask && !r->first_limit_mask) {
        r->first_limit_mask = mask;
        r->first_limit_step = r->steps;
    }
    return true;
}

bool c12_init(C12Run *run, const F11Plant *start, const F11World *world,
              double ground_down_m, unsigned horizon_steps)
{
    if (!run) return false;
    C12Run initial = {0};
    if (start && horizon_steps && isfinite(ground_down_m)) {
        initial.plant = *start;
        initial.horizon_steps = horizon_steps;
        initial.ground_down_m = ground_down_m;
        if (observe(&initial, world)) {
            initial.status = start->body.p[2] >= ground_down_m ? C12_GROUND : C12_RUNNING;
        }
    }
    if (initial.status == C12_INVALID) {
        *run = (C12Run){0};
        return false;
    }
    *run = initial;
    return true;
}

static void crossing(C12Run *next, const O10Truth *before)
{
    const O10Truth *after = &next->plant.body;
    double fraction = (next->ground_down_m - before->p[2]) / (after->p[2] - before->p[2]);
    double v[3];
    for (unsigned j = 0; j < 3; ++j) {
        v[j] = before->v[j] + fraction * (after->v[j] - before->v[j]);
    }
    next->ground_crossed = true;
    next->ground_time_s = ((double)(next->steps - 1u) + fraction) * F11_DT;
    next->ground_down_mps = v[2];
    next->ground_horizontal_mps = rm11_hypot(v[0], v[1]);
    next->status = C12_GROUND;
}

C12Status c12_step(C12Run *run, const F11World *world,
                   const F11Actuators *command, unsigned substeps)
{
    return c12_latched_step(run, world, command, command, 0u, substeps);
}

C12Status c12_latched_step(C12Run *run, const F11World *world,
                           const F11Actuators *previous, const F11Actuators *command,
                           unsigned latch_us, unsigned substeps)
{
    if (!run) return C12_INVALID;
    if (run->status != C12_RUNNING) return run->status;
    F11Loads check;
    const double *force = run->plant.body.specific_force;
    if (latch_us > F11_FRAME_US || !substeps || substeps > 16u ||
        !f11_bounds(previous) || !f11_bounds(command) ||
        run->steps >= run->horizon_steps || !isfinite(run->ground_down_m) ||
        run->ground_crossed || run->plant.body.p[2] >= run->ground_down_m ||
        !isfinite(force[0]) || !isfinite(force[1]) || !isfinite(force[2]) ||
        !f11_loads(&run->plant, world, &check)) {
        run->status = C12_INVALID;
        return run->status;
    }
    /* Only the local copy sees the latch state. Do not report a partial
     * frame even when the second segment leaves the numerical domain. */
    C12Run next = *run;
    ++next.steps;
    if ((latch_us && !f11_integrate_us(&next.plant, world, previous, latch_us, substeps)) ||
        (latch_us < F11_FRAME_US &&
         !f11_integrate_us(&next.plant, world, command, F11_FRAME_US - latch_us, substeps)) ||
        !observe(&next, world)) {
        run->status = C12_NUMERIC;
        return run->status;
    }
    if (next.plant.body.p[2] >= next.ground_down_m) {
        crossing(&next, &run->plant.body);
    } else if (next.steps == next.horizon_steps) {
        next.status = C12_HORIZON;
    }
    *run = next;
    return run->status;
}
