/* Synthetic near-hover experiments only. No device or actuator interface. */
#ifndef T6_CONTROL10_H
#define T6_CONTROL10_H
#include <stdbool.h>
#include <stdint.h>
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "rate.h"
#endif

/* All positions/velocities in NED. Unit q (w,x,y,z) rotates FRD into NED.
 * Body rates are in rad/s. Absolute heading is in rad. */
typedef struct { double p[3], v[3], q[4], omega[3]; } C10Estimate;
typedef struct { double p[3], yaw; } C10Target;
typedef struct {
    double integral[3];  /* acceleration contribution, NED m/s^2 */
    double heading;      /* rate-limited, wrapped heading reference [rad] */
    double previous[4];  /* last accepted demand in N, N m */
    uint32_t tag;
    uint32_t started;
#if defined(OT_RATE_PID) && OT_RATE_PID
    OtRate rate;
#endif
} C10State;

/* Reset before first use. One state per independent stream. */
#ifdef __cplusplus
extern "C" {
#endif
void c10_reset(C10State *s);
/* Each accepted step advances exactly 5 ms. saturated refers to the
 * preceding allocation. demand = [upward body thrust, L, M, N].
 * Inputs, state and output must not overlap. On false neither *s nor
 * demand changes. Do not consume or replay the old output on failure. */
bool c10_step(C10State *s, const C10Estimate *e, const C10Target *t,
              bool saturated, double demand[4]);
#ifdef __cplusplus
}
#endif
#endif
