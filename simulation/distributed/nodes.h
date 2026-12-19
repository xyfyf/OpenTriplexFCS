/* SPDX-License-Identifier: GPL-3.0-or-later
 * Host SIL. Each process owns exactly one role and no peer state. */
#ifndef OT_DISTRIBUTED_NODES_H
#define OT_DISTRIBUTED_NODES_H

#include "guard12.h"
#include "transport12.h"

enum { D13_REJOIN = 20, D13_COPIES = 24 };
enum { D13_STRICT, D13_ONE_FRAME, D13_TWO_CLEAN };
enum { D13_NORMAL, D13_ISOLATE, D13_DIRECT, D13_LOCAL, D13_ENDPOINT };
enum { D13_STEP_N = 800 };
enum { D13_CONFIRM = 3, D13_EXTRA = 6, D13_COAST_FRAMES = 100 };
enum {
    D13_IMU = 1, D13_VETO = 2, D13_LATE_TASK = 4, D13_CHECK_HEIGHT = 8,
    D13_NO_TRACKER = 16, D13_FEED_FORWARD = 32, D13_RATE_GUARD = 64,
    D13_INERTIAL_GUARD = 128, D13_DUAL_WINDOW = 256
};
enum { D13_RATE_FRAMES = 20 };
enum { D13_SPAN = 20, D13_LONG_SPAN = 200 };
enum { D13_RATE_WINDOW = 40, D13_RATE_LIMIT = 1600 };
enum { D13_PRIMARY_STEP = 1, D13_DOPPLER_STEP = 2,
       D13_PAIR_USED = 4, D13_ACCEL_VALID = 8 };
enum { D13_PRIMARY, D13_REFERENCE, D13_UNAVAILABLE };
enum D13LaneStatus {
    D13_SENT, D13_SENSOR, D13_CONTROL, D13_INHIBITED, D13_INVALID
};

typedef struct {
    double primary, doppler, accel;
} D13MotionPoint;

typedef struct {
    D13MotionPoint window[D13_LONG_SPAN];
    unsigned count, cursor, suspect[2][2], disagreement, agreement;
    unsigned reversed;
    bool pair, veto, renewal_required, positive;
} D13History;

/* Experimental backup for a simultaneous step on both vertical rates.
 * A continuous IMU history starts at the synthetic stationary origin. */
typedef struct {
    unsigned tick;
    bool valid, trusted;
    double primary, doppler, down, accel;
} D13RateSample;

typedef struct {
    D13RateSample last;
    unsigned clean, age;
    double velocity, down, correction, initial_error, output;
    double residual[D13_RATE_WINDOW];
    bool ready, refusal, recovered, anchored;
    double integrated, last_accel;
    unsigned last_tick;
} D13RateBackup;

/* Independent lane memory. No remote decision or fault-injection fields.
 * Record evidence only for a completed publication. */
typedef struct {
    unsigned candidate, count, active, accel_valid;
    double accel, error, predicted, observed, reference;
} D13Evidence;

typedef struct {
    double down, velocity, accel;
    unsigned age;
    bool enabled, valid, used;
    bool control, adjusted;
    double local_down;
} D13Coast;

typedef struct {
    double reading[2], sent[2], total, rate, moment, accel, error;
    bool fresh, low_speed;
} D13Interval;

typedef struct {
    D13Interval points[D13_EXTRA + 2];
    unsigned cursor, count;
    bool enabled, sustained, compensated;
} D13Integral;

typedef struct {
    D13Evidence evidence;
    unsigned samples, confirm;
    D13Coast coast;
    D13Integral integral;
    double published[F11_STATIONS], older[2], measured[2];
    double rate, moment, error_sum;
    bool windowed, use_rate;
    double local_rate;
} D13Descent;

typedef struct {
    O10State devices;
    F11Law law;
    G12State monitor;
    V11State vertical;
    uint32_t generation;
    unsigned index, next, ticks, height_source, limited, quality;
    double primary_down, accel;
    D13History history;
    D13RateBackup backup;
    bool rate_enabled;
    unsigned policy, noise_n;
    D13Descent descent;
    double path, support, local_n, climb_accel;
    bool mark;
} D13Lane;

typedef struct {
    F11Plant stimulus; /* truth is for synthetic devices only */
    double pressure_pa, down_bias_m, down_rate_bias_mps;
    double tracker_bias_m, doppler_bias_mps;
    unsigned frame, flags;
} D13Sample;

typedef struct {
    uint32_t generation[N12_LANES];
    unsigned good[N12_LANES], blocked, next;
    unsigned index, holds;
    double primary, secondary; /* local thrust & tilt OR one surface */
    /* Optional experimental revalidation after a single local gap.
     * Retain the last approved offer, never a peer's receiver history. */
    M11Offer last;
    unsigned full, bridge, remaining;
    bool gap, limit_step;
} D13End;

typedef struct {
    unsigned lane, path;
    uint32_t arrival;
    N12Packet wire;
} D13Copy;

typedef struct {
    unsigned seen, eligible, votes, selected, rejected, stale, late;
    unsigned generation_change;
} D13Decision;

#ifdef __cplusplus
extern "C" {
#endif

bool d13_start(D13Lane *lane, unsigned index, uint32_t generation, unsigned first);
void d13_rate_backup(D13RateBackup *state, D13RateSample current);
void d13_coast(D13Coast *state, bool fresh, bool paired, const V11Pair *pair, double accel);
void d13_observe_loss(D13Descent *state, unsigned policy, const F11Sense *sense,
                      bool accel_valid, double accel);
bool d13_control(D13Descent *state, unsigned policy, F11Law *law, F11Sense *sense,
                 const F11Target *target, double climb_accel, F11Action *action);
void d13_published(D13Descent *state, const F11Action *action);
void d13_interrupted(D13Descent *state);
void d13_height(D13Lane *lane, unsigned flags, unsigned tick, bool measured,
                const V11Pair *pair, C10Estimate *nav);
unsigned d13_tick(D13Lane *lane, const D13Sample *sample, N12Packet out[2]);
bool d13_open(D13End *end, unsigned index);
bool d13_decide(D13End *end, unsigned frame, const D13Copy *copies,
                unsigned count, D13Decision *decision);

#ifdef __cplusplus
}
#endif
#endif
