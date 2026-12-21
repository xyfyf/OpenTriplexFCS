/* SPDX-License-Identifier: GPL-3.0-or-later
 * Sensor-to-command API for the local route controller. No clock, plant,
 * fault injector, heap, RTOS or device transport is required. The owner
 * supplies three separately qualified estimates for a 5 ms logical frame. */
#ifndef PILOT11_H
#define PILOT11_H
#include "flight11.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "modes.h"

enum F11PilotStatus {
    F11_PILOT_OK,
    F11_PILOT_INPUT,
    F11_PILOT_SEQUENCE,
    F11_PILOT_SENSORS,
    F11_PILOT_PATH,
    F11_PILOT_CONTROL,
    F11_PILOT_CONSENSUS,
    F11_PILOT_LIMIT
};
enum F11GateRule {
    F11_GATE_LOCAL,
    F11_GATE_PAIR,
    F11_GATE_MIDPOINT,
    F11_GATE_TERMINAL,
    F11_GATE_DEPARTURE,
    F11_GATE_MOMENTS
};
enum F11RotorStage { F11_ROUTE_REFERENCE, F11_DEPARTURE_HOLD, F11_TERMINAL_HOLD };
/* Optional airborne hover guidance. A nonzero evidence mask must share
 * at least two lanes with the eventual complete-command vote. */
typedef struct {
    unsigned stage, evidence;
    double height_m, climb_mps, acceleration_mps2;
} F11RotorReference;
typedef struct {
    uint32_t frame, sample_frame[3];
    unsigned valid, brake;
    F11Sense lane[3];
    OtSelection selection;
    F11RotorReference rotor;
    F11ThrustLimits thrust_limits;
    unsigned reused_feedback; /* mask of lanes with an unchanged actuator sample */
    OtEnvelopeLimits envelope;
} F11PilotInput;
/* Local inputs to the post-vote wind check. The reviewer refits the
 * timed wind from the original sample and its own pre-update history. */
typedef struct {
    unsigned valid, mode, flags;
    double blend, lateral_blend, heading_blend;
    double course_rad, lateral_mps2, longitudinal_mps2, vertical_mps2;
    double lateral_limit_mps2, requested_yaw_rad_s, correction_rad_s;
} F11WindWitness;
typedef struct {
    F11Law control;
    OtCursor route;
    unsigned healthy;
    OtModeState director;
    F11WindWitness wind;
} F11PilotLane;
/* Continuity belongs to the issued reference. Acquisition counters and
 * sensor evidence always belong to the individual lane. */
typedef struct {
    unsigned active;
    double speed_mps, acceleration_mps2;
} F11LaunchReference;
typedef struct {
    unsigned active;
    double speed_mps, braking_mps2, hold_acceleration_mps2;
} F11ApproachReference;
typedef struct {
    unsigned active, reshaped;
    double speed_mps, acceleration_mps2, hold_acceleration_mps2;
} F11TangentReference;
typedef struct {
    OtPlan plan;
    F11PilotLane lane[3];
    F11Actuators previous;
    uint32_t next;
    unsigned active, quarantine, brake, consecutive_limited;
    F11LaunchReference launch;
    /* Last issued along-track hover correction, separate from the
     * forward-only speed profile. Common to the next three candidates. */
    double hold_acceleration_mps2;
    F11ApproachReference approach;
    F11TangentReference tangent;
    F11YawHistory yaw;
    OtAttitudeHistory attitude; /* always the last issued reference, never a losing proposal */
    OtRateHistory rate_history;
    unsigned last_selected; /* owner of the last published automatic speed reference */
    unsigned last_votes;    /* supporters of this exact command, not all computed lanes */
    unsigned pending_readback; /* one unused observation from a two-lane hold */
    unsigned pending_launch; /* final departure observation was deferred */
    F11Actuators pending_measurement;
} F11Pilot;
/* One row per non-isolated tracking lane. With overlapping pairs the
 * unselected edge's third lane remains hot without earning a vote.
 * Rows outside tracking_mask are zero.
 * demand and residual use [total N, roll N m, pitch N m, yaw N m].
 * The residual refers to the winning command on this lane's measured
 * geometry. It does not estimate a motor's subsequent tracking lag. */
typedef struct {
    double demand[4], residual[4];
    unsigned limited, blocked_rate_axes;
    OtForceReport force;
    F11ClimbConstraint climb;
    F11MomentReport moments;
    F11RateBudget rate_budget;
    double integral_rad_s2[3]; /* after the actual winning allocation and reserve checks */
    OtRateHistory rate_history;
    unsigned rate_schedule_flags; /* observation and hold flags for this lane */
    F11WindWitness wind;
} F11LaneFeedback;
typedef struct {
    unsigned tracking_mask;
    F11LaneFeedback lane[3];
} F11IssuedFeedback;
typedef struct {
    uint32_t frame;
    unsigned sensed, computed, votes, selected, quarantine, brake;
    unsigned gate_rule, realigned; /* crossing policy and lanes recomputed */
    OtSetpoint target;
    F11Action action;
    OtModeReport guidance;
    unsigned resynchronized; /* shadow restart only, still quarantined */
    F11IssuedFeedback feedback;
    unsigned carried_readback;
} F11PilotOutput;

#ifdef __cplusplus
extern "C" {
#endif
/* Returns an OtPlanResult. Activation is deliberate, with an initial
 * publication and starting sequence. No implicit in-flight replanning. */
unsigned f11_pilot_init(F11Pilot *state, const OtRoute *route, const F11Actuators *previous,
                        uint32_t initial_frame);
/* Disjoint, caller-owned objects. A nonzero result leaves state and output
 * unchanged. It never authorizes repeating the previous actuator vector.
 * The caller must provide a separate supervisor for loss of the quorum,
 * unreliable common references, power limits and degraded aircraft modes. */
unsigned f11_pilot_step(F11Pilot *state, const F11PilotInput *sample, F11PilotOutput *out);
#ifdef __cplusplus
}
#endif
#endif
#endif
