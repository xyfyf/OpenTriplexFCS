/* SPDX-License-Identifier: GPL-3.0-or-later
 * Host-only test application. The command sink is an in-memory rigid body. */
#ifndef T10_TRIPLEX_H
#define T10_TRIPLEX_H
#include "observe10.h"
#include "control10.h"
#include "backup10.h"
#include "endpoint10.h"
#include "frame.h"
#include "guards10.h"
#include "vertical11.h"
#include "pad11.h"
#include "load10.h"

/* Keep the frozen C11 fixture reproducible. Both modern P and PID runs use
 * identical arbitration so their controller comparison is meaningful. */
#if OT_NAV_DIM != 15 || (defined(OT_RATE_PID) && OT_RATE_PID)
#define T10_TRACK_PUBLICATION 1
#else
#define T10_TRACK_PUBLICATION 0
#endif

enum T10Result {
    T10_OK, T10_BOOT, T10_SEQUENCE, T10_INPUT, T10_METROLOGY,
    T10_ACTUATOR, T10_QUORUM, T10_OUTPUT, T10_NUMERIC, T10_GUARD, T11_VERTICAL, T11_PAD
};
typedef struct {
    O10Truth body;
    double thrust[6];
} T10Plant;
typedef struct {
    unsigned frame;
    C10Target request;
    unsigned sensor_fault[3], position_bias_mask, corrupt_command_mask;
    unsigned backup_faults, endpoint_fault, failed_propulsors;
    double disturbance[3];       /* synthetic body moment N m */
    double extra_down_bias[3], extra_rate_bias[3]; /* SIL injection after each navigation update */
    double datum_shift[3]; /* measurement stimulus [down, rate, acceleration] */
    double height_check_bias;    /* synthetic external instrument, down positive */
    bool height_check_lost, request_transition;
    G10Input installation; /* supplemental synthetic loads and discrete inputs */
} T10Input;
typedef struct {
    unsigned frame, status, primary_ok, backup_ok, agreements, authority;
    unsigned isolated, unmet, selected, permitted_epoch, isolation_epoch;
    unsigned endpoint_reason, endpoint_mask, height_substituted;
    unsigned guard_reason, transition_denied, on_ground;
    unsigned vertical_fault, suspect_down, conditioned_down;
    unsigned pad_fault, pad_lock, pad_conflict;
    double independent_down, witness_residual;
    double range_residual[3], request[4], delivered[6];
} T10Record;
typedef struct {
    O10State sensors[3];
    C10State laws[3];
    B10State backup[2];
    E10State sink;
    G10State guard;
    T10Plant plant;
    V11State vertical;
    Z11Observer pad;
    State8 allocator;
    T10Record last, journal[64];
    unsigned misses[6], good[3], quarantined, count, wraps;
    unsigned terminal, backup_ticks, limited_ticks, peak_lanes_missing;
    bool started, backup_latched, guarded, conditioned;
} T10Run;

typedef struct {
    const char *source, *action;
    unsigned constrained_axes, diagnostic;
} A10Panel;
#ifdef __cplusplus
extern "C" {
#endif
A10Panel a10_status(const T10Record *r);

void t10_plant_reset(T10Plant *plant);
bool t10_plant_step(T10Plant *plant, const double command[6], unsigned failed,
                    const double disturbance[3]);
bool t10_power(const double thrust[6],double load[4]);
bool t10_init(T10Run *run);
/* Host-only cold initialization. Resets even a previously active run.
 * A failed review leaves the run stopped before frame zero. */
bool t10_init_from_stores(T10Run *run, const L10Triplex *stores,
                          uint32_t planned, L10Review *review);
unsigned t10_step(T10Run *run, const T10Input *in);
/* The guarded mode cannot revert to legacy admission during a run. */
unsigned t11_step(T10Run *run, const T10Input *in, const V11Pair *measurements);
/* Separate bounded SIL experiment. Choose before frame zero. */
unsigned t11_pad_step(T10Run *run,const T10Input *in,const V11Pair *measurements,
                      const Z11Input *pad,unsigned mode);
void t10_reset(void);
int t10_tick(unsigned frame);
int t10_report(void);
#ifdef __cplusplus
}
#endif
#endif
