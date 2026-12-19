/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic six-tilt experiment. A 5 ms host step, SI, NED and FRD.
 * Positive tilt rotates upward thrust toward body forward. No aircraft I/O. */
#ifndef TILT11_H
#define TILT11_H
#include "flight11.h"
#include "observe10.h"
#include "vertical11.h"

/* Modern P and PID variants share output and recovery logic. */
#if OT_NAV_DIM != 15 || (defined(OT_RATE_PID) && OT_RATE_PID)
#define F11_TRACK_PUBLICATION 1
#else
#define F11_TRACK_PUBLICATION 0
#endif

typedef struct {
    double mass, cg[3], rho, wind[3], lift_scale, drag_scale;
    double thrust_tau, tilt_tau, tilt_rate, surface_tau, winding;
    double moment[3];
    unsigned failed, jammed, stuck_surface, layout, supply_fault;
} F11World;
typedef struct {
    O10Truth body;
    F11Actuators actual;
} F11Plant;
typedef struct {
    double force[3], moment[3], aero[3], aero_moment[3];
    double speed, alpha, beta, pressure, lift, drag, cl;
} F11Loads;
#ifdef __cplusplus
extern "C" {
#endif
void f11_defaults(F11World *world);
bool f11_reset(F11Plant *plant,const F11World *world);
bool f11_loads(const F11Plant *plant,const F11World *world,F11Loads *out);
bool f11_integrate(F11Plant *plant,const F11World *world,const F11Actuators *command,
                   unsigned substeps);
#ifdef __cplusplus
}
#endif
#endif
