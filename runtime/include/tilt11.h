/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic six-tilt experiment. A 5 ms host step, SI, NED and FRD.
 * Positive tilt rotates upward thrust toward body forward. No aircraft I/O. */
#ifndef TILT11_H
#define TILT11_H
#include "control10.h"
#include "observe10.h"
#include "vertical11.h"

enum { F11_STATIONS=6, F11_SURFACES=4, F11_EFFECTORS=10, F11_HZ=200 };
#define F11_HALF_PI 1.57079632679489661923
#define F11_G 9.80665
#define F11_DT .005
typedef struct {
    double thrust[6], tilt[6], surface[4];
} F11Actuators;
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
typedef struct {
    double speed, acceleration, altitude, climb;
    double course, course_rate, path_n, path_e;
} F11Target;
typedef struct {
    C10Estimate nav;
    F11Actuators feedback;
    double speed, wind[3], density, mass, cg[3], wing_fraction, winding;
    unsigned unavailable, jammed, locked_surface, layout, supply_lost;
    bool retain, inhibit_unloading, measured_vertical_load, synchronize, fixed_heading;
} F11Sense;
typedef struct {
    double speed_i, height_i, pitch_ref, tilt_ref, roll_ref, crab;
    double last[4], residual[4];
    unsigned steps;
} F11Law;
typedef struct {
    F11Actuators command;
    double pitch_ref, roll_ref, yaw_ref, tilt_ref, force_goal, withheld, demand[4], residual[4];
    unsigned limited, iterations;
} F11Action;
typedef struct {
    double b[4][F11_EFFECTORS], lo[F11_EFFECTORS], hi[F11_EFFECTORS];
    double preference[F11_EFFECTORS], target[4];
} F11Problem;

typedef struct {
    double thrust[6], dual[4], cap_required, lower_bound;
    bool attainable;
} F11Hover;
/* Equal upper bounds, vertical axes, zero airspeed. Checks both a primal
 * allocation and a supporting dual inequality. No dynamic exit credit. */
bool f11_hover(double mass,double cg_x,double cg_y,unsigned failed,
               double cap,F11Hover *result);
/* Experimental winding pairs. A single remaining winding retains half
 * the static thrust bound by default. The _at variants parameterize this assumption. Layout 0 is baseline, 1 a screened alternative. */
unsigned f11_feed_id(unsigned layout,unsigned station,unsigned winding);
double f11_cap(unsigned layout,unsigned supply_lost,unsigned station);
double f11_cap_at(unsigned layout,unsigned supply_lost,unsigned station,double retained);
bool f11_zone_power(unsigned layout,unsigned supply_lost,const double thrust[6],
                    const double angle[6],double air_mps,double kw[4]);
bool f11_supply_hover(double mass,double cg_x,double cg_y,unsigned layout,
                      unsigned supply_lost,double cap,F11Hover *result);
bool f11_supply_hover_at(double mass,double cg_x,double cg_y,unsigned layout,
                         unsigned supply_lost,double cap,double retained,F11Hover *result);
void f11_defaults(F11World *world);
bool f11_reset(F11Plant *plant,const F11World *world);
bool f11_loads(const F11Plant *plant,const F11World *world,F11Loads *out);
bool f11_integrate(F11Plant *plant,const F11World *world,const F11Actuators *command,
                   unsigned substeps);
bool f11_bounds(const F11Actuators *a);
/* One station off, zero surfaces, constant moments. */
bool f11_collective(const F11Problem *problem,double *lower,double *upper);
bool f11_allocate(const F11Problem *problem,double solution[F11_EFFECTORS],
                  double residual[4],unsigned *iterations);
bool f11_recheck(const F11Sense *m,const F11Action *action);
bool f11_control(F11Law *state,const F11Sense *sense,const F11Target *target,F11Action *out);
/* Optional positive-up reference acceleration (m/s^2) in the distributed
 * experiment. Zero reproduces the original control law. */
bool f11_control_profile(F11Law *state, const F11Sense *sense, const F11Target *target,
                         double climb_accel, F11Action *out);
#endif
