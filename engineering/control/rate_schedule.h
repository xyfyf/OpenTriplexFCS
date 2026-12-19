/* SPDX-License-Identifier: GPL-3.0-or-later
 * Coefficients and common published weights for the optional rate loop.
 * Every three-axis array is ordered roll, pitch, yaw. */
#ifndef OT_RATE_SCHEDULE_H
#define OT_RATE_SCHEDULE_H
#include "rate.h"
#include <stdint.h>

typedef struct {
    OtRateGains axis[3];
} OtRateTable;

/* An entirely zero configuration preserves the original controller.
 * Enabled tables apply at weights 0, 0.5 and 1 respectively. */
typedef struct {
    double start_pa, full_pa, rise_per_s, fall_per_s;
    OtRateTable rotor, transfer, wing;
} OtRateSchedule;

typedef struct {
    unsigned active;
    uint32_t frame;
    double weight[3];
} OtRateHistory;

enum OtRateScheduleFlag {
    OT_RATE_SCHEDULE_ACTIVE = 1u,
    OT_RATE_SCHEDULE_RESET = 2u, /* first use or interrupted common history */
    OT_RATE_SCHEDULE_HELD = 4u,  /* no increase, reductions still allowed */
    OT_RATE_SCHEDULE_REUSED_READBACK = 8u /* same actuator sample as last accepted frame */
};

/* Origin is the previous accepted history. Goal is the measured target
 * before protection and slew limits. Only issued selects the coefficients. */
typedef struct {
    unsigned flags;
    OtRateHistory origin, issued;
    double pressure_pa, pressure_fraction, tilt_fraction, support_fraction;
    double goal[3];
    OtRateTable gains;
} OtRateScheduleReport;
#endif
