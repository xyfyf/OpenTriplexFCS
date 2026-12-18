/* SPDX-License-Identifier: GPL-3.0-or-later
 * Host SIL. Each process owns exactly one role and no peer state. */
#ifndef OT_DISTRIBUTED_NODES_H
#define OT_DISTRIBUTED_NODES_H

#include "guard12.h"
#include "transport12.h"

enum { D13_REJOIN = 20, D13_COPIES = 24 };
enum { D13_STRICT, D13_ONE_FRAME, D13_TWO_CLEAN };
enum { D13_IMU = 1, D13_VETO = 2, D13_LATE_TASK = 4 };
enum { D13_CHECK_HEIGHT = 8, D13_NO_TRACKER = 16, D13_FEED_FORWARD = 32 };
enum { D13_RATE_GUARD = 64, D13_RATE_FRAMES = 20 };
enum { D13_INERTIAL_GUARD = 128, D13_DUAL_WINDOW = 256 };
enum { D13_SPAN = 20, D13_LONG_SPAN = 200 };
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

typedef struct {
    O10State devices;
    F11Law law;
    G12State monitor;
    V11State vertical;
    uint32_t generation;
    unsigned index, next, ticks, height_source, limited, quality;
    double primary_down, accel;
    D13History history;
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
    bool gap;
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

bool d13_start(D13Lane *lane, unsigned index, uint32_t generation, unsigned first);
void d13_height(D13Lane *lane, unsigned flags, unsigned tick, bool measured,
                const V11Pair *pair, C10Estimate *nav);
unsigned d13_tick(D13Lane *lane, const D13Sample *sample, N12Packet out[2]);
bool d13_open(D13End *end, unsigned index);
bool d13_decide(D13End *end, unsigned frame, const D13Copy *copies,
                unsigned count, D13Decision *decision);

#endif
