/* SPDX-License-Identifier: GPL-3.0-or-later
 * Bounded local routes for the host controller. Positive height up, metre
 * coordinates in the same north/east frame as the navigation solution.
 * Turns are tangent fillets. The fly-by point need not be overflown. */
#ifndef OT_ROUTE_H
#define OT_ROUTE_H
#include "wing.h"

enum { OT_MAX_FIXES = 10, OT_MAX_LEGS = 2 * OT_MAX_FIXES - 2 };
enum OtEntry { OT_FROM_HOVER, OT_FROM_CRUISE };
enum OtLegPhase { OT_DEPART, OT_ENROUTE, OT_LOITER, OT_BRAKE, OT_HOLD };
enum OtPlanResult {
    OT_PLAN_OK,
    OT_PLAN_INPUT,
    OT_PLAN_RADIUS,
    OT_PLAN_REVERSAL,
    OT_PLAN_LENGTH,
    OT_PLAN_VERTICAL,
    OT_PLAN_BOUNDS
};
typedef struct {
    double north, east, height, radius; /* turn radius at this fix, unsigned */
} OtFix;
/* Optional distance-based terminal deceleration. An all-zero record
 * selects the original clock-based profile. Positive braking opposes travel. */
typedef struct {
    double deceleration_mps2, jerk_mps3, response_s, speed_margin_mps;
} OtApproachLimits;
enum OtApproachFlag {
    OT_APPROACH_MONITORING = 1u,
    OT_APPROACH_ACTIVE = 2u,
    OT_APPROACH_FAST = 4u,
    OT_APPROACH_RESERVE_USED = 8u,
    OT_APPROACH_MAX_BRAKE = 16u,
    OT_APPROACH_OVERRUN = 32u,
    OT_APPROACH_RESTRICTED = 64u
};
typedef struct {
    unsigned active, restricted;
    double speed_mps, braking_mps2;
    double last_along_mps, measured_braking_mps2;
    double hold_acceleration_mps2;
} OtApproachState;
typedef struct {
    unsigned flags;
    double along_mps, remaining_m, gate_m, stopping_m, margin_m;
    double reference_speed_mps, braking_mps2, jerk_mps3, measured_braking_mps2;
} OtApproachReport;
typedef struct {
    OtFix fix[OT_MAX_FIXES];
    unsigned count, entry;
    double speed, loiter_radius; /* signed metres, zero selects final braking */
    OtApproachLimits approach;
    double wind_speed_margin_mps; /* opt-in managed speed authority, 0..12 */
} OtRoute;
typedef struct {
    OtPath path;
    double start_n, start_e, end_n, end_e, start_course, end_course;
    double length, initial_h, final_h, climb_start, climb_end;
} OtLeg;
typedef struct {
    OtLeg leg[OT_MAX_LEGS];
    unsigned count, entry;
    double speed, takeoff_distance, braking_distance, loiter_radius;
    OtApproachLimits approach;
    double wind_speed_margin_mps;
} OtPlan;
typedef struct {
    uint32_t frame;
    unsigned started, leg, phase;
    uint32_t clock;
    double heading, anchor_n, anchor_e, height, entry_speed, entry_accel;
    double entry_climb;
    unsigned established_orbit; /* suppress entry blending on later laps */
    OtApproachState approach;
    unsigned diverted; /* tangent return, never release a planned descent */
} OtCursor;
typedef struct {
    uint32_t frame;
    double north, east, vn, ve, altitude;
    unsigned brake;
} OtPosition;
typedef struct {
    OtFlightRequest request;
    unsigned leg, phase;
    double altitude, climb, climb_accel, speed, acceleration;
    double progress, remaining, cross_track;
    OtApproachReport approach;
    unsigned diverted;
} OtSetpoint;
typedef struct {
    double speed, acceleration, distance, stop_distance;
} OtBrake;

#ifdef __cplusplus
extern "C" {
#endif
/* Compile once before activation. Keep the returned plan immutable for
 * the entire route. All functions leave outputs unchanged on failure. */
unsigned ot_plan(const OtRoute *route, OtPlan *out);
bool ot_brake(double speed, double acceleration, double elapsed, OtBrake *out);
bool ot_follow(const OtPlan *plan, OtCursor *cursor, const OtPosition *position, OtSetpoint *out);
/* Enter braking from the last accepted selected reference. The caller
 * must supply the cursor and setpoint of the first braking frame. */
bool ot_capture_return(OtCursor *cursor, const OtPosition *position, double course, double speed,
                       double acceleration, double height, double climb, OtSetpoint *out);
const char *ot_leg_phase(unsigned phase);
#ifdef __cplusplus
}
#endif
#endif
