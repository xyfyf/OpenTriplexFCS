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
typedef struct {
    OtFix fix[OT_MAX_FIXES];
    unsigned count, entry;
    double speed, loiter_radius; /* signed metres, zero selects final braking */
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
} OtPlan;
typedef struct {
    uint32_t frame;
    unsigned started, leg, phase;
    uint32_t clock;
    double heading, anchor_n, anchor_e, height, entry_speed, entry_accel;
    double entry_climb;
    unsigned established_orbit; /* suppress entry blending on later laps */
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
