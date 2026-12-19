/* SPDX-License-Identifier: GPL-3.0-or-later
 * Per-lane NED wind observations. Both microsecond clocks share one epoch.
 * A fully zeroed stamp disables the estimator and clears its history. */
#ifndef OT_WIND_TREND_H
#define OT_WIND_TREND_H
#include <stdint.h>

typedef struct {
    unsigned valid;
    uint32_t time_us, release_us;
} OtWindStamp;

enum OtWindTrendFlag {
    OT_WIND_TREND_ACTIVE = 1u, /* only this flag authorizes rate use */
    OT_WIND_TREND_REPEAT = 2u, /* same sample, no extra observations */
    OT_WIND_TREND_RESET = 4u,  /* new acquisition or lost time continuity */
    OT_WIND_TREND_NOISY = 8u,  /* peak vector fit error exceeds 0.20 m/s */
    OT_WIND_TREND_STALE = 16u, /* sample age exceeds 100 ms */
    OT_WIND_TREND_FAST = 32u,  /* vector rate exceeds 4 m/s^2 */
    OT_WIND_TREND_WARMUP = 64u /* fewer than 5 anchors or span under 300 ms */
};
enum { OT_WIND_TREND_POINTS = 9 };

typedef struct {
    uint32_t time_us;
    double wind_mps[3];
} OtWindPoint;

typedef struct {
    OtWindStamp last;
    double last_wind_mps[3];
    unsigned samples;
    OtWindPoint anchor[OT_WIND_TREND_POINTS]; /* oldest first, at least 50 ms apart */
} OtWindHistory;

typedef struct {
    unsigned flags, samples;
    uint32_t age_us, span_us;
    double rate_mps2[3], error_mps; /* NED, maximum vector fit residual */
} OtWindTrend;
#endif
