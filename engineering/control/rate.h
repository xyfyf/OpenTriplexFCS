/* SPDX-License-Identifier: GPL-3.0-or-later
 * Fixed-step (5 ms) simulation. One zero-initialized state per logical lane. */
#ifndef OT_RATE_H
#define OT_RATE_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    double integral[3], omega[3], filtered_accel[3], target[3]; /* omega after input filter */
    double p[3], d[3], ff[3], prior_i[3], free_i[3], shortfall[3];
    uint32_t frame;
    unsigned primed, blocked, reseed, mode;
} OtRate;
enum { OT_HOVER_RATE, OT_CONVERSION_RATE };

#ifdef __cplusplus
extern "C" {
#endif
/* Use on the tentative lane state before computing a numbered frame.
 * Re-seed the derivative following an interruption. Duplicate and stale
 * stamps (half-range serial arithmetic) leave the state unchanged. Callers
 * must reject those measurements before calling ot_rate_step. */
void ot_rate_frame(OtRate *s, uint32_t frame);
/* Command and measurement in rad/s, kp in 1/s. Returns angular acceleration
 * in rad/s^2 before body inertia, gyroscopic coupling and output limits.
 * Integral contribution changes only for the following frame. */
bool ot_rate_step(OtRate *s, unsigned mode, const double commanded[3], const double omega[3],
                  const double kp[3], double accel[3]);
/* Total signed (requested - allocated) / inertia for this frame, rad/s^2.
 * Replaces any provisional feedback, without integrating twice. */
bool ot_rate_feedback(OtRate *s, const double shortfall[3]);
/* Additional directions with insufficient moment reserve. Bits 0, 1 and 2
 * select roll, pitch and yaw. Higher bits are invalid. A masked direction
 * can unwind existing trim to zero but cannot accumulate beyond it.
 * shortfall retains the measured signed residual. blocked records only
 * axes whose candidate integral actually changed. Zero masks select the
 * ordinary feedback path. Invalid input leaves the state untouched. */
bool ot_rate_feedback_limited(OtRate *s, const double shortfall[3], unsigned negative_mask,
                              unsigned positive_mask);
#ifdef __cplusplus
}
#endif
#endif
