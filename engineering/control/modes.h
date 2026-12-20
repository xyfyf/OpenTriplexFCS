/* SPDX-License-Identifier: GPL-3.0-or-later
 * Temporary flight-director selections within a supervised local route.
 * All zero is the original route. No device or autopilot transport here. */
#ifndef OT_MODES_H
#define OT_MODES_H
#include "route.h"

enum OtLateralMode { OT_LNAV, OT_TRACK_SELECT, OT_HEADING_SELECT };
enum OtVerticalMode { OT_VNAV, OT_ALTITUDE_SELECT, OT_VERTICAL_SPEED };
enum OtSpeedMode { OT_PLAN_SPEED, OT_GROUND_SPEED, OT_TRUE_AIRSPEED };
enum OtSelectedAxis { OT_LATERAL = 1u, OT_VERTICAL_AXIS = 2u, OT_SPEED_AXIS = 4u };
enum OtSelectionLock { OT_SELECTION_UNLOCKED, OT_CORRIDOR_LOCK, OT_GATE_LOCK };
enum OtModeFlag {
    OT_SELECTION_EXPIRED = 1u,
    OT_SELECTION_INVALID = 2u,
    OT_SELECTION_INHIBITED = 4u,
    OT_WIND_UNREACHABLE = 8u,
    OT_PATH_GUARD = 16u,
    OT_GATE_APPROACH = 32u,
    OT_HEIGHT_CAPTURED = 64u,
    OT_REJOINING = 128u,
    OT_SELECTION_INTERRUPTED = 256u,
    OT_COURSE_LIMITED = 512u,
    OT_SPEED_LIMITED = 1024u,
    OT_SELECTION_LOW_AIRSPEED = 2048u,
    OT_SELECTION_HIGH_AIRSPEED = 4096u,
    OT_VERTICAL_PATH_LIMIT = 8192u,
    OT_SELECTION_RELEASE_LIMIT = 16384u /* speed excursion while unwinding acceleration */
};
enum { OT_SELECTION_MAX_AGE = 40 };

enum OtWindControl {
    OT_WIND_OFF,
    OT_WIND_NOMINAL,
    OT_WIND_ADJUSTING,
    OT_WIND_RESUMING,
    OT_WIND_BLOCKED
};
/* The speed interval is for the requested ground direction. It does
 * not authorize a step to goal_mps. The director publishes the shaped
 * ground_speed_mps separately. See WindTriangle.hpp for constraint bits. */
typedef struct {
    unsigned status, constraints;
    double planned_mps, min_ground_mps, max_ground_mps, goal_mps;
    double floor_tas_mps, planned_tas_mps, goal_tas_mps;
    double bearing_rad, goal_heading_rad, acceleration_mps2;
} OtWindReport;

/* One target for all tangents in a group of close, level fly-by turns.
 * A zero flags field means that ordinary speed guidance still owns it. */
enum OtTurnFlag {
    OT_TURN_ACTIVE = 1u,
    OT_TURN_INSIDE = 2u,
    OT_TURN_GROUP = 4u,
    OT_TURN_REVERSAL = 8u,
    OT_TURN_NO_SPEED = 16u,
    OT_TURN_ENTRY_SHORT = 32u,
    OT_TURN_EXIT_SHORT = 64u,
    OT_TURN_NO_AUTHORITY = 128u,
    OT_TURN_ADJUSTING = 256u,
    OT_TURN_MEASURED = 512u,
    OT_TURN_ENVELOPE = 1024u,
    OT_TURN_ROLLOUT = 2048u, /* a previous arc still contributes to roll feed-forward */
    OT_TURN_REJOIN = 4096u   /* acquire turn speed from an existing selection */
};
typedef struct {
    unsigned flags, constraints, first_leg, last_leg, turns;
    double distance_to_entry_m, preview_m, exit_room_m;
    double min_ground_mps, max_ground_mps, goal_mps;
    double speed_mps, acceleration_mps2, measured_along_mps;
    double reference_motion_m, measured_motion_m;
    double required_m, margin_m, exit_required_m;
    double max_lateral_mps2, max_roll_rate_rad_s;
} OtTurnReport;

typedef struct {
    uint32_t issued_frame;
    unsigned lateral, vertical, speed_mode;
    double angle_rad;    /* clockwise from true north, [-pi,pi] */
    double height_m;     /* local height, up, including vertical-speed capture */
    double vertical_mps; /* signed, up, used only for OT_VERTICAL_SPEED */
    double speed_mps;
} OtSelection;

typedef struct {
    OtSelection selection;
    OtTrackSample ground;
    double wind_down, distance_to_gate;
    unsigned established; /* acquired wing authority, no active protection */
    /* The triplex pilot supplies a lane-specific lift floor. A zero
     * value keeps the standalone kinematic director's lower limit off. */
    double min_tas_mps;
    double wind_speed_margin_mps; /* zero selects manual/plan modes only */
    unsigned corridor_held;       /* previous accepted protection on the original path */
    double bank_rad;              /* measured right bank, retained during LNAV selection */
} OtModeInput;

typedef struct {
    uint32_t frame;
    unsigned axes;
    /* OtSelectionLock. Release lateral selection for a corridor lock,
     * or all selections after a gate has forced a route rejoin. */
    unsigned path_lock;
    double course_rad, height_m, climb_mps, speed_mps, acceleration_mps2;
    unsigned wind_active; /* the speed profile is owned by wind guidance */
} OtModeState;

typedef struct {
    unsigned selected, rejoining, flags;
    double course_rad, ground_speed_mps, height_m, climb_mps;
    OtWindReport wind;
    OtTurnReport turn;
} OtModeReport;

#ifdef __cplusplus
extern "C" {
#endif
/* Update one lane, after nominal route sequencing and before energy control.
 * An invalid selection falls back to the supervised route. Invalid local
 * state or navigation rejects the update and leaves all three objects intact. */
bool ot_select_modes(OtModeState *state, const OtModeInput *input, OtSetpoint *route,
                     OtModeReport *report);
#ifdef __cplusplus
}
#endif
#endif
