/* SPDX-License-Identifier: GPL-3.0-or-later
 * Offline, open-loop continuation of a copied 6-DoF plant. No flight I/O. */
#ifndef OT_MOTION12_H
#define OT_MOTION12_H

#include "tilt11.h"

#define C12_GROUND_DOWN_M 0.75 /* assumed plane below the initial hover origin */
enum { C12_DEFAULT_STEPS = 400 };
typedef enum C12Status {
    C12_INVALID, C12_RUNNING, C12_GROUND, C12_NUMERIC, C12_HORIZON
} C12Status;
enum C12Limit {
    C12_ROLL = 1, C12_PITCH = 2, C12_YAW = 4, C12_ALPHA = 8, C12_DOWN_SPEED = 16
};
typedef struct {
    F11Plant plant; /* last valid sample, never replaced by a failed trial */
    C12Status status;
    unsigned steps, horizon_steps; /* successful 5 ms intervals */
    unsigned limit_mask, first_limit_mask, first_limit_step;
    double roll, pitch, yaw, alpha, pressure; /* radians and Pa */
    double ground_down_m;
    bool ground_crossed;
    /* Interpolated within the last interval. Valid only if ground_crossed. */
    double ground_time_s, ground_down_mps, ground_horizontal_mps;
} C12Run;

#ifdef __cplusplus
extern "C" {
#endif

/* Step 0 is the start of the uncommitted interval. Initial limits count.
 * At or below the assumed plane, status is GROUND with no new crossing. */
bool c12_init(C12Run *run, const F11Plant *start, const F11World *world,
              double ground_down_m, unsigned horizon_steps);

/* Supply the physical world (including live fault masks), the whole applied
 * command, possibly mixed from several endpoints, and 1..16 RK4 substeps
 * for this interval. No inferred command, hold, fault memory or controller.
 * A first limit does not stop the run. Terminal calls are idempotent. */
C12Status c12_step(C12Run *run, const F11World *world,
                   const F11Actuators *command, unsigned substeps);

/* One 5000 us frame. Use previous up to latch_us, then command. Both
 * requests must be valid even at 0 (all new) and 5000 (all previous).
 * The same physical faults apply from frame start. Each nonempty part
 * takes 1..16 RK4 substeps. Failure preserves the last valid sample.
 * Limits and plane crossing use only 5 ms endpoints. Excursions inside
 * the frame can be missed. The caller retains the command history. */
C12Status c12_latched_step(C12Run *run, const F11World *world,
                           const F11Actuators *previous, const F11Actuators *command,
                           unsigned latch_us, unsigned substeps);
const char *c12_status(C12Status status);

#ifdef __cplusplus
}
#endif
#endif
