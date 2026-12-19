/* SPDX-License-Identifier: GPL-3.0-or-later
 * Offline research. No physical output, network interface or task creation. */
#ifndef OT_BENCH12_H
#define OT_BENCH12_H

#include "guard12.h"
#include "transport12.h"

typedef struct {
    /* Each three-bit mask refers to COM lanes P1..P3. */
    unsigned power_loss, monitor_veto, slow_watchdog, missing_done;
    unsigned freeze_clock, freeze_witness, skip_clock, skip_witness;
    unsigned blind_echo, false_echo;
    unsigned completion[3];   /* 0..49, nominal 20 */
    unsigned freeze_at;       /* slot 0..49 in the first affected frame */
    unsigned delay_us[2];     /* simulated link latency after the grant */
    /* Additional age for one copy, e.g. serialization and queue occupancy.
     * Zero for all legacy cases. Indexed by destination, path and source. */
    uint16_t queued_us[N12_ENDS][N12_PATHS][N12_LANES];
    unsigned silence[2], corrupt[2], replay[2], old_epoch[2], conflict[2], repeat[2];
    unsigned cut[10][2];      /* lane mask suppressed at one receiver on one path */
    int rx_offset_us[10];     /* error of each receiver clock */
    bool reverse_order;
} B12Faults;

enum B12Outcome {
    B12_OK, B12_INVALID, B12_FLIGHT, B12_NO_PAIR, B12_SPLIT, B12_CHECKBACK, B12_ENCODING
};
typedef struct {
    unsigned frame, cause, control, phase, proposals, permits[2], valid_path[2], eligible;
    unsigned fast_fault, window_fault, echo_fault, stale_grant, repeated_grant, uncommanded;
    unsigned rejected[N12_STATUSES], accepted, lost, destinations, no_pair, disagreement;
    unsigned voted[10], selected[10], observed[10], conflict_mask, rejected_mask;
    bool committed;
} B12Report;

typedef struct {
    G12State guard[3];
    unsigned mark, off, latched_echo, stopped, witness_stopped;
    N12Packet history[3][2];
    unsigned history_valid[2];
    M11Receipt last[10];
    uint32_t epoch, commits;
} B12Fabric;

typedef struct {
    M11Run flight;
    B12Fabric fabric;
    B12Report report;
    bool terminal;
} B12Run;

#ifdef __cplusplus
extern "C" {
#endif
void b12_defaults(B12Faults *faults);
bool b12_init(B12Run *run, const F11World *world, uint32_t epoch);
unsigned b12_step(B12Run *run, const M11Input *stimulus, const B12Faults *faults);
/* Invalid banks or overlapping inputs leave pending untouched. A rejected
 * frame preserves the live flight and fabric state in pending except for
 * failure diagnostics. Publish only after B12_OK and the partition's own
 * epoch, deadline and readback checks. */
unsigned b12_prepare(const B12Run *live,B12Run *pending,const M11Input *stimulus,
                     const B12Faults *faults);
const char *b12_reason(unsigned status);
#ifdef __cplusplus
}
#endif
#endif
