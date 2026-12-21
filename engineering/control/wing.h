/* SPDX-License-Identifier: GPL-3.0-or-later
 * Per-lane conversion and fixed-wing control for the six-tilt research
 * model. Use a zeroed OtWing for each lane. SI, radians, local NED.
 * Positive height, climb and vertical acceleration point up. */
#ifndef OT_WING_H
#define OT_WING_H
#include <stdbool.h>
#include <stdint.h>
#include "slip.h"
#include "wind_trend.h"
#include "attitude_profile.h"

enum OtRequest { OT_VERTICAL, OT_OUTBOUND, OT_CRUISE, OT_INBOUND, OT_INHIBIT };
enum OtFlightMode {
    OT_ROTOR,
    OT_ACCELERATE,
    OT_TRANSFER,
    OT_WING,
    OT_RELOAD,
    OT_DECELERATE,
    OT_FALLBACK
};
enum OtWingFlag {
    OT_LOW_LIFT = 1u,
    OT_LOW_SPEED = 2u,
    OT_HIGH_ALPHA = 4u,
    OT_TILT_LAG = 8u,
    OT_WAIT_STABLE = 16u,
    OT_OVERSPEED = 32u,
    OT_POWER_LIMIT = 64u,
    OT_PITCH_LIMIT = 128u,
    OT_BANK_LIMIT = 256u,
    OT_WIND_LIMIT = 512u,
    OT_TIMED_OUT = 1024u,
    OT_NO_AUTHORITY = 2048u,
    OT_FRAME_GAP = 4096u,
    OT_SINK = 8192u,
    OT_RETURN_LATCH = 16384u,
    OT_OUTSIDE_PATH = 32768u,
    OT_LIFT_FORECAST = 65536u,
    OT_CLIMB_LIMIT = 131072u,
    OT_ALLOCATION_LIMIT = 262144u,
    OT_ROTOR_SHORTFALL = 524288u,
    OT_TILT_SUPPORT_LIMIT = 1048576u,
    OT_FLOW_CAUTION = 2097152u,
    OT_FLOW_LIMIT = 4194304u,
    OT_TRANSFER_PAUSED = 8388608u,
    OT_ENERGY_DEFICIT = 16777216u,
    OT_CORRIDOR_HELD = 33554432u,
    OT_CORRIDOR_CORRECTION = 67108864u,
    OT_CORRIDOR_RESTRICTED = 134217728u,
    OT_RELOAD_LIMITED = 268435456u,
    OT_WAIT_FOR_ROTORS = 536870912u,
    OT_VECTOR_LIMIT = 1073741824u /* the allocated split restricts forward tilt */
};
/* Outside the positive ISO C int range. Keep this bit distinct from
 * OT_TRANSFER_PAUSED, which denotes a departure procedure veto. */
#define OT_READBACK_HOLD UINT32_C(0x80000000)
enum OtPathKind { OT_TANGENT, OT_LINE, OT_ORBIT };

/* TANGENT follows a moving reference point with specified curvature.
 * LINE follows an infinite directed line. ORBIT uses the point as center
 * and positive radius for clockwise. Curvature is in 1/m. */
typedef struct {
    unsigned kind;
    double north, east, course, curvature, radius;
} OtPath;
/* Only affects feed-forward. Zero half-width keeps the geometric
 * curvature of the path. Measured fix passage never uses this window. */
typedef struct {
    double half_width_m, curvature_per_m, gradient_per_m2;
} OtTurnPreview;
/* Optional fixed-wing lateral containment. Both zero disables it. */
typedef struct {
    double half_width_m, response_s;
} OtCorridorLimits;
/* Per-direction moment floors [N m]. All zero disables the test.
 * Positive values for all axes require the projected support model. */
typedef struct {
    double roll_nm, pitch_nm, yaw_nm;
    unsigned coupled; /* 1 also reserves the eight simultaneous sign combinations */
} OtMomentFloor;
/* Shared intersection of independently measured limits. Zero disables. */
typedef struct {
    unsigned active, hold;
    double tilt_ceiling_rad, positive_load_g;
} OtEnvelopeLimits;
/* Preferred fractions of each side's collective, ordered by decreasing
 * lateral arm. All zero preserves the original allocation. */
typedef struct {
    double outer, middle, inner;
} OtCruiseSplit;
typedef struct {
    uint32_t frame;
    unsigned intent;
    OtPath path;
    double heading_limit; /* zero for full circle, otherwise |yaw| in rad */
    OtTurnPreview turn;
    unsigned wind_blocked;   /* no authorized speed can maintain this bearing */
    unsigned pause_transfer; /* no increase in tilt or wing authority */
    OtCorridorLimits corridor;
    OtPath corridor_path;         /* original line or orbit even during selected heading */
    unsigned repeated_feedback;   /* same actuator observation as last accepted frame */
    unsigned defer_release;       /* compatible peer still needs rotor-borne evidence */
    unsigned pair_release;        /* peer has just caught up to a one-frame deferral */
    double min_projected_support; /* nominal six-axis control, zero disables, otherwise .90..1 */
    unsigned heading_selected;    /* a selected heading already determines its ground track */
    unsigned await_readback_pair; /* transfer lacks two eligible new actuator observations */
    unsigned carried_feedback; /* unused transfer evidence from the preceding hold */
    OtEnvelopeLimits envelope;
} OtFlightRequest;
typedef struct {
    double north, east, vn, ve, wind_n, wind_e;
    double ground_speed, lateral_budget;
} OtTrackSample;
typedef struct {
    double course, curvature, error, along, across, intercept, bearing;
    double crab, yaw, bank, yaw_rate, lateral, speed_air, lookahead;
    unsigned flags;
    double turn_curvature, turn_gradient, capture_weight;
} OtTrack;

/* Nominal, common-tilt geometry only. An upper bound on the next
 * thrust request cannot establish delivered force or available power. */
typedef struct {
    unsigned active, can_support;
    double measured_fraction, combined_fraction, thrust_bound_n, tilt_ceiling;
} OtRotorSupport;
/* Frozen 3-D air-path projection of the six thrust axes. An empty
 * record keeps stand-alone wing users on the scalar energy law. */
enum OtPowerPathStatus {
    OT_PATH_POWER_OFF,
    OT_PATH_POWER_USABLE,
    OT_PATH_POWER_NO_AXIS,
    OT_PATH_POWER_NO_SUPPORT
};
typedef struct {
    unsigned status;
    double tas_mps, axial_fraction, minimum_up_n;
    double minimum_air_force_n, maximum_air_force_n;
} OtPowerPath;

enum OtClimbPowerFlag {
    OT_CLIMB_POWER_ACTIVE = 1u,
    OT_CLIMB_POWER_UNAVAILABLE = 2u,
    OT_CLIMB_POWER_LOW_LIFT = 4u,
    OT_CLIMB_POWER_BELOW_LEVEL = 8u,
    OT_CLIMB_POWER_ABOVE_LEVEL = 16u,
    OT_CLIMB_POWER_LIMITED = 32u
};
typedef struct {
    OtPowerPath path;
    unsigned flags;
    double tas_rate_mps2, minimum_tas_mps, lift_ratio, drag_n;
    double minimum_excess_w, maximum_excess_w, kinetic_w;
    double minimum_ground_climb_mps, maximum_ground_climb_mps;
    double requested_mps, ceiling_mps, permitted_mps;
} OtClimbPower;

enum OtReloadReason {
    OT_RELOAD_OBSERVED = 1u,
    OT_RELOAD_NO_DATA = 2u,
    OT_RELOAD_SUPPORT = 4u,
    OT_RELOAD_TILT = 8u,
    OT_RELOAD_SINK = 16u,
    OT_RELOAD_RESIDUAL = 32u,
    OT_RELOAD_PROJECTED = 64u,
    OT_RELOAD_REPEAT = 128u,
    OT_RELOAD_HOVER_SAMPLE = 256u,
    OT_RELOAD_PEER = 512u,
    OT_RELOAD_RELEASE = 1024u,
    OT_RELOAD_COMMAND_LIMIT = 2048u, /* present allocation vetoed the dwell */
    OT_RELOAD_PAIRED = 4096u         /* prior deferred sample plus a fresh peer */
};
typedef struct {
    unsigned flags, samples;
    double tilt_lag_rad, tilt_spread_rad, horizontal_mps, climb_mps;
    double future_axial_mps, usable_wing_fraction, required_rotor_fraction;
    double rotor_fraction, combined_fraction;
    double previous_thrust_residual_n, previous_pitch_residual_nm;
} OtReloadReport;

/* Input has no truth, plant, fault-injection or simulation-time pointers.
 * residual is the previous signed request minus allocation in N and N m. */
typedef struct {
    OtFlightRequest request;
    OtTrackSample track;
    double altitude, climb, airspeed, alpha, beta, bank, pitch, wind_down;
    double height_sp, climb_sp, accel_sp, climb_accel_sp;
    double density, mass, support, tilt_min, tilt_max, tilt_command;
    double thrust_deficit, pitch_deficit;
    unsigned degraded;
    OtRotorSupport rotor;
    /* The optional body rates and the last issued yaw residual must
     * belong to the same lane. Zero gyro_valid withdraws slip correction. */
    unsigned gyro_valid;
    double body_q_rad_s, body_r_rad_s, yaw_deficit_nm;
    OtPowerPath power_path;
    OtWindStamp wind_stamp; /* zero if there is no independent acquisition time */
    double heading_rad;     /* measured body yaw, not ground track */
} OtWingInput;

/* Local flow estimate from navigation and wind. These are research
 * limits in radians, not calibrated stall or sideslip vane readings. */
enum OtFlowLimit { OT_FLOW_UPPER_ALPHA = 1u, OT_FLOW_LOWER_ALPHA = 2u, OT_FLOW_BETA = 4u };
typedef struct {
    unsigned active, held, clear_samples;
    double alpha_rad, beta_rad, alpha_rate_rad_s, beta_rate_rad_s;
} OtFlowHistory;
typedef struct {
    OtFlowHistory history;
    unsigned limiting;
    double min_alpha_rad, max_alpha_rad, max_abs_beta_rad;
    double bank_fraction, climb_fraction, pitch_floor_rad, pitch_ceiling_rad;
} OtFlowProtection;

/* Fixed-wing speed priority during a sustained power shortfall.
 * Rates are specific energy rates (W/kg). Climb is positive up. */
typedef struct {
    unsigned active, held, evidence, recovery;
    double deficit_w_kg, loss_w_kg, ceiling_mps;
} OtEnergyHistory;
typedef struct {
    OtEnergyHistory history;
    unsigned limiting;
    double requested_mps, permitted_mps;
} OtEnergyProtection;

typedef struct {
    unsigned held, clear_samples, restricted_samples;
} OtCorridorHistory;
typedef struct {
    OtCorridorHistory history;
    unsigned active, reasons, corrected;
    OtCorridorLimits limits;
    double course_rad, error_m, along_mps, across_mps, curvature_per_m;
    double turn_mps2, available_mps2, stopping_m, margin_m, max_closing_mps;
    double original_mps2, boundary_mps2, command_mps2;
    /* Raw bank and local air projection used for this observation.
     * Positive edge_sign means the right boundary is threatened. */
    double bank_rad, vertical_mps2, wind_along_mps, wind_across_mps;
    double edge_sign, reverse_s, establish_s, outward_mps2, drift_mps;
    double delay_m, roll_m, wind_projection;
    int boundary_side; /* +1 upper bound, -1 lower bound, 0 no active bound */
} OtCorridorReport;

typedef struct {
    uint32_t frame;
    unsigned started, mode, stable, elapsed, poor, vertical, returning, timed_out;
    unsigned protection, recovery;
    double blend, lateral_blend, heading_blend, power_i, balance_i, tas, accel, yaw_offset;
    OtFlowHistory flow;
    OtEnergyHistory energy_guard;
    OtCorridorHistory corridor;
    unsigned measured_reload;  /* retain only previously established wing control */
    unsigned release_deferred; /* fresh, complete dwell held for one publication */
    OtSlipHistory slip;
    OtWindHistory wind_history;
    double wind_correction_rad_s;
} OtWing;
/* The two axial rates estimate overlapping effects. Forecast with the
 * most adverse observation. Requested and applied yaw are increments. */
typedef struct {
    OtWindTrend trend;
    double axial_rate_mps2, tas_axial_rate_mps2, forecast_rate_mps2;
    double base_yaw_rad_s, requested_yaw_rad_s, correction_rad_s;
    double gust_reserve_mps; /* additional TAS floor from a timed adverse wind trend */
} OtWindResponse;
/* Predicted reserve is a short trend extrapolation, not a guarantee.
 * Forces are normalized by mass. Positive climb acceleration is up. */
typedef struct {
    double forecast_axial_mps, forecast_reserve;
    double available_mps2, climb_limit_mps2, vertical_mps2;
    double requested_turn_mps2, tas_floor_mps, tas_rate_feed_mps2;
} OtWingLoad;

typedef struct {
    OtTrack track;
    unsigned mode, flags;
    double blend, lateral_blend, heading_blend, tilt_ceiling, tilt_rate, reserve, min_tas, tas,
        tas_sp;
    double lateral_limit;
    double energy, balance, power_sp, power_measured, climb_demand;
    double thrust_accel, vertical_accel, pitch_upper, rate_ff;
    OtWingLoad load;
    OtRotorSupport rotor;
    double roll_rate_ff;
    OtFlowProtection flow;
    OtEnergyProtection energy_guard;
    OtCorridorReport corridor;
    OtReloadReport reload;
    OtSlipReport slip;
    OtClimbPower climb_power;
    double climb_feed_mps2;       /* signed feed after both climb limits */
    unsigned measured_protection; /* current or latched alarms, excludes reference clipping */
    OtWindResponse wind_response;
} OtWingCommand;

typedef struct {
    double q[4]; /* unit body-to-NED quaternion, scalar first */
    double roll, pitch, yaw, yaw_rate, heading_gain;
    double roll_rate;  /* derivative about the desired body X axis */
    double pitch_rate; /* about the horizontal right axis of the desired heading */
} OtAttitudeInput;
typedef struct {
    double tilt_error[2], heading_error, heading_weight;
    double feedforward[3], body_rate[3];
} OtAttitude;

#ifdef __cplusplus
extern "C" {
#endif
/* Both functions leave caller state and output untouched on invalid input.
 * A frame number identifies one sample. Serial gaps drop acquisition credit
 * and reset derivative history. A duplicate or stale frame is rejected. */
bool ot_track(const OtPath *path, const OtTrackSample *sample, OtTrack *out);
/* Resolve the normal-axis alignment before applying the heading twist. */
bool ot_attitude(const OtAttitudeInput *input, OtAttitude *out);
bool ot_wing_step(OtWing *state, const OtWingInput *input, OtWingCommand *out);
const char *ot_wing_mode(unsigned mode);
#ifdef __cplusplus
}
#endif
#endif
