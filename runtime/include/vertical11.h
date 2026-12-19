/* SPDX-License-Identifier: GPL-3.0-or-later
 * Vertical consistency experiment, local level, origin fixed at initialization.
 * Inputs are measurements only. Never pass a fault mask or plant state here. */
#ifndef VERTICAL11_H
#define VERTICAL11_H
#include <stdbool.h>
#include <stdint.h>

enum { V11_PERIOD_US=5000, V11_MAX_AGE_US=1500, V11_MAX_FRAMES=40000 };
enum V11Result {
    V11_OK, V11_SEQUENCE, V11_SOURCE, V11_AGE, V11_DATA,
    V11_DISAGREE, V11_EXPIRED, V11_UNOBSERVABLE, V11_RATE, V11_INERTIAL
};
typedef struct {
    uint64_t time_us;
    unsigned frame, domain;
    double value;
    bool valid;
} V11Sample;
typedef struct {
    V11Sample local_down_m, doppler_down_mps;
} V11Pair;
typedef struct {
    unsigned next, compared, bad_rate, fault, divergent, sustained[4], latched;
    uint64_t last_us[2];
    double integral_m, last_rate, residual_m, max_error_m;
    double previous_accel, delta_v[2], anchor_v[2], closure;
    unsigned checked, started[2], mismatch;
    bool initialized, primed, allow_outage;
    unsigned lost;
    double track_at_loss,rate_integral;
} V11State;

#ifdef __cplusplus
extern "C" {
#endif
void v11_reset(V11State *s);
/* Alternative SIL policy. Requires a complete starting pair and permits
 * only an explicit single loss. The missing path stays excluded. */
void v11_outage_trial_reset(V11State *s);
unsigned v11_observe(V11State *s, unsigned frame, const V11Pair *pair);
/* Bits 0..2 refer to primary down positions, bit 3 to the original monitor.
 * An invalid channel does not count in the sustained-error test. */
unsigned v11_compare(V11State *s, const double down[4], const double rate[3], unsigned valid);
/* Two overlapping four-second velocity closures. A missing acceleration
 * quorum invalidates the history instead of extrapolating old data. */
unsigned v11_motion(V11State *s,const double down_accel[3],unsigned valid);
/* Deterministic sensor emulator. Simulator/test side only. */
V11Pair v11_instruments(unsigned frame, double local_down, double down_rate);
#ifdef __cplusplus
}
#endif
#endif
