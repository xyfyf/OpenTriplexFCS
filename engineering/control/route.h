/* SPDX-License-Identifier: GPL-3.0-or-later
 * Bounded local routes for the host controller. Positive height up, metre
 * coordinates in the same north/east frame as the navigation solution.
 * Turns are tangent fillets. The fly-by point need not be overflown. */
#ifndef OT_ROUTE_H
#define OT_ROUTE_H
#include "wing.h"
#include "rate_schedule.h"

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
/* Optional measured departure from an airborne hover. An all-zero
 * configuration selects the original clock-based acceleration. */
typedef struct {
    double max_lead_mps, extra_straight_s, height_loss_m, sink_mps;
} OtLaunchLimits;
enum OtLaunchFlag {
    OT_LAUNCH_ACTIVE = 1u,
    OT_LAUNCH_LEAD = 2u,
    OT_LAUNCH_HEIGHT = 4u,
    OT_LAUNCH_SINK = 8u,
    OT_LAUNCH_SUPPORT = 16u,
    OT_LAUNCH_LAG = 32u,
    OT_LAUNCH_CORRIDOR = 64u,
    OT_LAUNCH_GAP = 128u,
    OT_LAUNCH_PAUSE = 256u,
    OT_LAUNCH_NO_PROGRESS = 512u,
    OT_LAUNCH_DISTANCE = 1024u,
    OT_LAUNCH_SPEED = 2048u,
    OT_LAUNCH_TIMEOUT = 4096u,
    OT_LAUNCH_ABORT = 8192u,
    OT_LAUNCH_ACQUIRED = 16384u,
    OT_LAUNCH_ALLOCATION = 32768u,
    OT_LAUNCH_REQUESTED = 65536u,
    OT_LAUNCH_PEER = 131072u,   /* stricter decision by a compatible peer */
    OT_LAUNCH_GUARD = 262144u,  /* present wing command blocks handover */
    OT_LAUNCH_CAPTURE = 524288u /* release the last hover correction before accelerating */
};
typedef struct {
    uint32_t frame;
    unsigned valid, can_support, wing_established, allocation_limited;
    double climb_mps, combined_fraction, tilt_lag_rad, tilt_spread_rad, axial_mps;
    unsigned repeated;
    /* Signed correction from the previous accepted hold or capture.
     * Zero for a direct launch without a preceding position hold. */
    double hold_acceleration_mps2;
} OtLaunchEvidence;
typedef struct {
    unsigned initialized, paused, clear_samples, slow_samples, stalled_samples, stable_samples;
    double speed_mps, acceleration_mps2, progress_speed_mps;
    uint32_t frame, total_frames;
    unsigned finished; /* acquired or aborted, no automatic second departure */
} OtLaunchState;
typedef struct {
    unsigned flags, stable_samples, slow_samples, stalled_samples;
    /* In CAPTURE only, acceleration is a signed position correction.
     * The forward speed reference stays at zero until it is released. */
    double along_mps, lead_mps, reference_mps, acceleration_mps2, jerk_mps3;
    double height_loss_m, climb_mps, combined_fraction, tilt_lag_rad, tilt_spread_rad;
    double reserve_m, stop_m, straight_remaining_m;
} OtLaunchReport;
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
    OT_APPROACH_RESTRICTED = 64u,
    OT_APPROACH_PAUSED = 128u, /* release commanded braking at the jerk limit */
    OT_APPROACH_UNREACHABLE = 256u,
    OT_APPROACH_PEER_PAUSE = 512u
};
typedef struct {
    unsigned active, restricted;
    double speed_mps, braking_mps2;
    double last_along_mps, measured_braking_mps2;
    double hold_acceleration_mps2;
    unsigned shortage_samples;
} OtApproachState;
typedef struct {
    unsigned flags;
    double along_mps, remaining_m, gate_m, stopping_m, margin_m;
    double reference_speed_mps, braking_mps2, jerk_mps3, measured_braking_mps2;
    double motion_m; /* excludes the reaction allowance */
    unsigned shortage_samples;
} OtApproachReport;
/* Clock-based final leg and diversions onto the current or selected
 * tangent. A pause changes speed shaping, never the stopping point. */
enum OtTangentFlag {
    OT_TANGENT_ACTIVE = 1u,
    OT_TANGENT_PAUSED = 2u,
    OT_TANGENT_PEER_PAUSE = 4u,
    OT_TANGENT_RESHAPED = 8u, /* original brake clock no longer owns speed */
    OT_TANGENT_HOLD = 16u,
    OT_TANGENT_UNREACHABLE = 32u,
    OT_TANGENT_OVERRUN = 64u,
    OT_TANGENT_RESTRICTED = 128u
};
typedef struct {
    unsigned active, reshaped, restricted, shortage_samples;
    double speed_mps, acceleration_mps2, hold_acceleration_mps2;
} OtTangentState;
typedef struct {
    unsigned flags, shortage_samples;
    double along_mps, remaining_m, stopping_m, margin_m;
    /* Signed forward acceleration. HOLD uses only the position term. */
    double speed_mps, acceleration_mps2, hold_acceleration_mps2, jerk_mps3;
} OtTangentReport;
typedef struct {
    OtFix fix[OT_MAX_FIXES];
    unsigned count, entry;
    double speed, loiter_radius; /* signed metres, zero selects final braking */
    OtApproachLimits approach;
    double wind_speed_margin_mps; /* opt-in managed speed authority, 0..12 */
    OtLaunchLimits launch;
    OtCorridorLimits corridor;
    double min_projected_support; /* weight fraction, 0 or .90..1 */
    OtMomentFloor moment_floor;
    OtAttitudeLimits attitude_limits;
    OtRateSchedule rate_schedule;
    unsigned schedule_allocation;
    OtCruiseSplit cruise_split;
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
    OtLaunchLimits launch;
    OtCorridorLimits corridor;
    double min_projected_support;
    OtMomentFloor moment_floor;
    OtAttitudeLimits attitude_limits;
    OtRateSchedule rate_schedule;
    unsigned schedule_allocation;
    OtCruiseSplit cruise_split;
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
    OtLaunchState launch;
    OtTangentState tangent;
} OtCursor;
typedef struct {
    uint32_t frame;
    double north, east, vn, ve, altitude;
    unsigned brake;
    OtLaunchEvidence launch;
    unsigned pause_braking; /* 1 local, 2 compatible peer */
    /* The longitudinal state came from the previous voted frame. A
     * lane-local measurement gap still resets consecutive evidence. */
    unsigned published_reference;
} OtPosition;
/* Spatial reference retained while the speed director owns ds/dt.
 * Four zeros indicate a level leg or a separate vertical procedure. */
typedef struct {
    double initial_m, final_m, start_m, end_m;
} OtHeightProfile;
typedef struct {
    OtFlightRequest request;
    unsigned leg, phase;
    double altitude, climb, climb_accel, speed, acceleration;
    double progress, remaining, cross_track;
    OtApproachReport approach;
    unsigned diverted;
    OtLaunchReport launch;
    OtHeightProfile profile;
    OtTangentReport tangent;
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
