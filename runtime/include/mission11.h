/* SPDX-License-Identifier: GPL-3.0-or-later
 * Local path-tracking, six-tilt simulation, no connection to airframes. */
#ifndef MISSION11_H
#define MISSION11_H
#include "tilt11.h"
#include "vote11.h"
#include "guards10.h"
#include "drift11.h"

enum { M11_FRAMES=27600 };
enum { M11_WIND_STEP=1, M11_LOAD_STEP=2, M11_PRESSURE=4, M11_SUPPORT=8, M11_SIDE=16 };
enum M11Phase {
    M11_HOVER, M11_CLIMB, M11_LEVEL, M11_OUTBOUND, M11_CRUISE, M11_INBOUND,
    M11_STABILIZE, M11_DESCENT, M11_FINAL, M11_ABORT, M11_FORWARD, M11_FIXED, M11_RETAIN
};
enum M11Code {
    M11_OK,M11_INPUT,M11_SEQUENCE,M11_SENSORS,M11_VERTICAL,M11_AIRDATA,
    M11_CONTROL,M11_QUORUM,M11_EFFECTOR,M11_POWER,M11_LIMIT,M11_NUMERIC,
    M11_ENVELOPE,M11_ENERGY,M11_NO_EXIT,M11_DELIVERY
};
typedef struct {
    F11World world;
    unsigned frame, sensor_fault[3], witness_outage, frozen_taps, blocked_refs, voltage_fault, current_fault;
    double pitot_offset[3], height_offset[3], air_reference_error[3];
    double load_bias, side_load_bias, mass_error, cg_error[3], density_error, zone_extra_kw[4];
    double tracker_bias_m, doppler_bias_mps;
    unsigned command_fault, substeps;
    double cruise_mps,turn_rad,assumed_winding; /* zero selects the default 0.5 */
    bool delayed_loss; /* counterfactual: amplitude-only loss detector */
    bool raw_pitot; /* counterfactual: use pressure down to the zero code */
    bool hold_wind; /* counterfactual: no side-load update after the hold */
    bool follow_wind; /* counterfactual: keep a disputed wind reference */
    bool fixed_heading; /* counterfactual: suppress crosswind heading correction */
    bool hold_schedule; /* continue tilt request after a jam, counterfactual */
    bool force_return; /* counterfactual experiment only */
#if defined(OT_RATE_PID) && OT_RATE_PID
    bool managed; /* feedback-gated handover and wing guidance */
    double wing_climb; /* optional change of cruise height in metres */
#endif
} M11Input;
typedef struct {
    unsigned frame, phase, status, detail, primary, votes, selected;
    unsigned air_flags, pressure_ok, air_disagree, down_suspect, shared_down;
    unsigned jammed, failed, stuck_surface, limited, iterations, supply_lost, shortfall;
    double zone_kw[4];
    double air_mps, independent_mps, measured_support, max_zone_kw;
    double roll, pitch, yaw, alpha, vertical_error, speed_error;
    double cross_track,track_speed;
    double tilt_min,tilt_max,peak_residual,energy_kwh,hover_need;
    F11Target target;
    F11Action action;
#if defined(OT_RATE_PID) && OT_RATE_PID
    double climb_accel;
    unsigned wing_votes, return_votes;
#endif
} M11Record;
typedef struct {
    F11Plant plant;
    O10State sensors[3];
    F11Law law[3];
    V11State vertical;
    D11State horizontal;
    G10State guard;
    F11Actuators last_command, previous;
    double pressure[3],held_pressure[3],measured_support,energy_kwh;
    double abort_speed,abort_height,wind[3];
    double wind_history[20][3],wind_hold[3],wind_adjust[2];
    unsigned wind_slot;
    unsigned air_flags,support_disagreement;
    unsigned lost[6],decay[6],stuck[6],surface[4],good[3],plateau[6];
    unsigned pressure_valid,failed,jammed,stuck_surface,quarantined;
    unsigned abort_frame,limited_ticks,consecutive_limited;
    unsigned next,terminal,divert_frame,layout,supply_lost,missing_current[4];
    double divert_speed,divert_height,hover_need,local_n[3];
    double path_n,path_e,course,turn_rad,assumed_winding;
    double start_height,start_climb,braking_time,withheld_mps;
#if F11_TRACK_PUBLICATION
    double entry_acceleration;
#endif
    unsigned governed;
    bool initialized,aborted,diverted,fixed,holding;
#if defined(OT_RATE_PID) && OT_RATE_PID
    bool managed,return_requested;
    double wing_climb, cruise_setting, abort_accel, abort_climb;
    unsigned wing_frames;
#endif
    M11Record last;
} M11Run;

/* Optional software-in-the-loop transport. Each eligible lane emits its
 * own complete offer. The transport must stage all endpoint receipts.
 * Only a successful return from m11_step_connected commits a frame. */
typedef struct {
    M11Ballot ballot;
    F11Actuators delivered;
} M11Receipt;
typedef struct {
    unsigned offline;
    void *context;
    bool (*exchange)(void *context, unsigned frame, unsigned eligible,
                     const M11Offer offers[3], M11Receipt *receipt);
} M11Network;

/* Evaluate into a disjoint host bank. Invalid banks, overlapping inputs
 * or an invalid network descriptor leave pending untouched. A rejected
 * frame restores the live state in pending with failure diagnostics only.
 * Publish only M11_OK. A callback must keep its context outside both
 * banks and stage its own external effects. NULL network selects local voting. */
#ifdef __cplusplus
extern "C" {
#endif
unsigned m11_prepare(const M11Run *live,M11Run *pending,const M11Input *input,
                     const M11Network *network);
unsigned m11_step_connected(M11Run *run,const M11Input *input,const M11Network *network);

bool m11_reference(unsigned frame,double cruise_mps,F11Target *r,unsigned *phase);
bool m11_init(M11Run *run,const F11World *initial);
unsigned m11_step(M11Run *run,const M11Input *input);
const char *m11_phase(unsigned phase);
const char *m11_code(unsigned status);
#ifdef __cplusplus
}
#endif
#endif
