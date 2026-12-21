/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Controller types shared by the route library and the host plant. */
#ifndef FLIGHT11_H
#define FLIGHT11_H
#include "control10.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "wing.h"
#include "rate_schedule.h"
#endif
enum { F11_STATIONS = 6, F11_SURFACES = 4, F11_EFFECTORS = 10, F11_HZ = 200 };
#define F11_HALF_PI 1.57079632679489661923
#define F11_G 9.80665
#define F11_DT .005
#define F11_THRUST_STEP_N 200.
#define F11_SURFACE_STEP_RAD .014
typedef struct {
    double thrust[6], tilt[6], surface[4];
} F11Actuators;
#if defined(OT_RATE_PID) && OT_RATE_PID
/* One shared, read-only constraint on the six command variables. Zeroed
 * selects the original movement box. A cap never overrides the slew rate. */
typedef struct {
    unsigned active;
    double upper_n[F11_STATIONS];
} F11ThrustLimits;
/* Last accepted yaw reference. Kept distinct from the measured attitude
 * and the per-lane rate controller. Angles in radians. */
typedef struct {
    unsigned active;
    uint32_t frame;
    double yaw_rad, heading_blend;
} F11YawHistory;
/* The preceding accepted publication, not the lagged position readback,
 * defines the local movement box for the next allocation. */
typedef struct {
    OtFlightRequest request;
    F11Actuators previous;
    double climb_accel;
    F11ThrustLimits thrust_limits;
    OtMomentFloor moment_floor;
    unsigned defer_moments; /* pilot may request a conservative retry, never a release */
    OtAttitudeLimits attitude_limits;
    OtRateSchedule rate_schedule;
    unsigned schedule_allocation;
    unsigned bounded_recovery; /* isolated single-fault study, never a route publication */
    OtCruiseSplit cruise_split;
} F11Flight;

/* One angular acceleration demand, before the allocation residual is
 * known. The retained integral acts now. The candidate is for next frame. */
typedef struct {
    OtRateGains gains;
    double command_rad_s, target_rad_s, measured_rad_s, filtered_rad_s2;
    double proportional_rad_s2, retained_rad_s2, derivative_rad_s2, feedforward_rad_s2;
    double candidate_rad_s2, acceleration_rad_s2, gyroscopic_nm, demand_nm;
} F11RateAxis;
typedef struct {
    unsigned active;
    uint32_t frame;
    OtRateScheduleReport schedule;
    F11RateAxis axis[3];
} F11RateReport;

/* Single-axis alternatives in the current publication box. Each
 * direction keeps the collective, other two moments and support floor.
 * A missing witness grants no authority, even with zero residuals. */
enum F11MomentStatus {
    F11_MOMENT_OFF,
    F11_MOMENT_SOLVED,
    F11_MOMENT_LOW_SUPPORT,
    F11_MOMENT_UNVERIFIED,
    F11_MOMENT_BOX_UNVERIFIED
};
/* Corner index bits 0,1,2 choose positive roll, pitch and yaw. Each
 * scale applies to all three signed floor values at that corner. */
typedef struct {
    unsigned active, short_corners;
    double floor_nm[3], scale[8], minimum_scale;
} F11MomentBox;
typedef struct {
    double growth_fraction;
    unsigned limited_mask, unwind_exceeded_mask;
} F11RateBudget;
typedef struct {
    unsigned status;
    unsigned negative_mask, positive_mask; /* short axes, bits 0..2 = roll/pitch/yaw */
    double required_up_n, protected_up_n;
    double negative_nm[3], positive_nm[3]; /* nonnegative magnitudes */
    F11MomentBox box;
} F11MomentReport;

/* Projected forces are conditional on frozen attitude and thrust.
 * Only the measured fields use actual thrust readback. All forces are N.
 * One-axis authority intervals are separate, without moment constraints. */
enum OtVectorFlag {
    OT_VECTOR_ACTIVE = 1u,
    OT_VECTOR_HELD = 2u,   /* forward movement reduced */
    OT_VECTOR_SHORT = 4u,  /* allowed angle still lacks support */
    OT_VECTOR_SPLIT = 8u,  /* current split short, same-total upper bound sufficient */
    OT_VECTOR_TOTAL = 16u, /* even the same-total upper bound is too small */
    OT_VECTOR_BACK = 32u   /* reverse travel is never delayed by this guard */
};
typedef struct {
    unsigned flags;
    double course_rad, floor_fraction, required_up_n, total_n;
    double measured_up_n, measured_along_n, measured_right_n;
    double allocated_up_n, allocated_along_n, allocated_right_n;
    double min_up_n, max_up_n, min_along_n, max_along_n;
    double previous_up_n, proposed_up_n, allowed_up_n, margin_n;
    double previous_tilt_rad, proposed_tilt_rad, allowed_tilt_rad;
} OtVectorReport;

/* Only an accepted moment-preserving redistribution carries a baseline.
 * The baseline belongs to this frame's bounded solve, not to a motor
 * readback or an earlier command. It is never sent to the actuators. */
enum OtBalanceMethod {
    OT_BALANCE_NONE = 0u,
    OT_BALANCE_MOTORS = 1u,
    OT_BALANCE_COORDINATED = 2u,
    OT_BALANCE_UNCHANGED = 3u /* enabled, retained the initial allocation */
};
typedef struct {
    unsigned method;
    double original_thrust_n[F11_STATIONS], original_surface_rad[F11_SURFACES];
    double check_tilt_rad, before_up_n, after_up_n, delta_along_n, delta_right_n;
} OtBalanceReport;

/* Longitudinal integration is provisional until the winning command is
 * known. Values are retained after decay and before this frame's error,
 * or proposed after local mode limits. Replays never integrate twice. */
typedef struct {
    double speed_mps2, height_mps2, power_w_kg, balance_mps;
} F11IntegralValues;
typedef struct {
    unsigned active;
    double tas_rate_mps2, ceiling_mps;
} F11ClimbConstraint;
typedef struct {
    unsigned active;
    uint32_t frame;
    double course_rad, along_n, up_n, minimum_up_n;
    F11IntegralValues retained, proposed;
    F11ClimbConstraint climb;
} F11ForceTrial;
enum OtForceFlag {
    OT_FORCE_ACTIVE = 1u,
    OT_FORCE_FLOOR_IMPOSSIBLE = 2u, /* no split reaches the minimum */
    OT_FORCE_FLOOR_MISSED = 4u,     /* issued split is below the minimum */
    OT_FORCE_ALONG_MISSED = 8u,
    OT_FORCE_UP_MISSED = 16u,
    OT_FORCE_ALONG_OUTSIDE = 32u, /* request outside reachable interval */
    OT_FORCE_UP_OUTSIDE = 64u
};
enum OtIntegralBlock {
    OT_BLOCK_SPEED = 1u,
    OT_BLOCK_HEIGHT = 2u,
    OT_BLOCK_POWER = 4u,
    OT_BLOCK_BALANCE = 8u
};
typedef struct {
    double requested_n, issued_n, residual_n, lower_n, upper_n;
} OtAxisForce;
/* Both axes refer to rotor forces only. If the floor is impossible,
 * the intervals describe the unconstrained actuator box. Otherwise the
 * two intervals are separate projections subject to the same floor. */
typedef struct {
    unsigned flags, blocked;
    double course_rad, minimum_up_n;
    OtAxisForce along, up;
} OtForceReport;
#endif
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
#if defined(OT_RATE_PID) && OT_RATE_PID
    OtWindStamp wind_stamp;
#endif
} F11Sense;
typedef struct {
    double speed_i, height_i, pitch_ref, tilt_ref, roll_ref, crab;
    double last[4], residual[4];
    unsigned steps;
#if defined(OT_RATE_PID) && OT_RATE_PID
    OtRate rate;
    OtWing wing;
    F11YawHistory yaw;
    F11ForceTrial force_trial;
    unsigned moment_hold; /* this frame was recomputed without growing wing authority */
    OtAttitudeHistory attitude;
    OtRateHistory rate_history;
#endif
} F11Law;
typedef struct {
    F11Actuators command;
    double pitch_ref, roll_ref, yaw_ref, tilt_ref, force_goal, withheld, demand[4], residual[4];
    unsigned limited, iterations;
#if defined(OT_RATE_PID) && OT_RATE_PID
    OtWingCommand wing;
    unsigned slew_mask;
    double yaw_rate_rad_s; /* yaw feed-forward applied to attitude control */
    OtVectorReport thrust_vector;
    OtBalanceReport balance;
    F11MomentReport moments;
    unsigned moment_hold;
    OtAttitudeReport attitude_profile;
    F11RateReport rates;
    double surface_priority;
#endif
} F11Action;
typedef struct {
    double b[4][F11_EFFECTORS], lo[F11_EFFECTORS], hi[F11_EFFECTORS];
    double preference[F11_EFFECTORS], target[4];
} F11Problem;

typedef struct {
    double thrust[6], dual[4], cap_required, lower_bound;
    bool attainable;
} F11Hover;
#ifdef __cplusplus
extern "C" {
#endif
/* Equal upper bounds, vertical axes, zero airspeed. Checks both a primal
 * allocation and a supporting dual inequality. No dynamic exit credit. */
bool f11_hover(double mass, double cg_x, double cg_y, unsigned failed, double cap,
               F11Hover *result);
/* Experimental winding pairs. A single remaining winding retains half
 * the static thrust bound by default. The _at variants parameterize this assumption. Layout 0 is baseline, 1 a screened alternative. */
unsigned f11_feed_id(unsigned layout, unsigned station, unsigned winding);
double f11_cap(unsigned layout, unsigned supply_lost, unsigned station);
double f11_cap_at(unsigned layout, unsigned supply_lost, unsigned station, double retained);
bool f11_zone_power(unsigned layout, unsigned supply_lost, const double thrust[6],
                    const double angle[6], double air_mps, double kw[4]);
bool f11_supply_hover(double mass, double cg_x, double cg_y, unsigned layout, unsigned supply_lost,
                      double cap, F11Hover *result);
bool f11_supply_hover_at(double mass, double cg_x, double cg_y, unsigned layout,
                         unsigned supply_lost, double cap, double retained, F11Hover *result);
bool f11_bounds(const F11Actuators *a);
/* One station off, zero surfaces, constant moments. */
bool f11_collective(const F11Problem *problem, double *lower, double *upper);
bool f11_allocate(const F11Problem *problem, double solution[F11_EFFECTORS], double residual[4],
                  unsigned *iterations);
bool f11_recheck(const F11Sense *m, const F11Action *action);
bool f11_control(F11Law *state, const F11Sense *sense, const F11Target *target, F11Action *out);
#if defined(OT_RATE_PID) && OT_RATE_PID
/* The request owns lateral geometry. The target supplies the longitudinal
 * and vertical profile. The staged state is committed only after recheck. */
bool f11_fly(F11Law *state, const F11Sense *sense, const F11Target *target, const F11Flight *flight,
             F11Action *out);
bool f11_publication_ok(const F11Sense *sense, const F11Flight *flight, const F11Action *action);
#endif
/* Optional positive-up reference acceleration (m/s^2) in the distributed
 * experiment. Zero reproduces the original control law. */
bool f11_control_profile(F11Law *state, const F11Sense *sense, const F11Target *target,
                         double climb_accel, F11Action *out);
#ifdef __cplusplus
}
#endif
#endif
