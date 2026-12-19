/* SPDX-License-Identifier: GPL-3.0-or-later
 * Per-lane sideslip control state. SI units, FRD axes, zero-initialize.
 * The frame marker survives a reset. Inactive dynamics are always zero. */
#ifndef OT_SLIP_H
#define OT_SLIP_H
#include <stdint.h>

enum OtSlipFlag {
    OT_SLIP_ACTIVE = 1u,
    OT_SLIP_DISABLED = 2u,  /* authority withdrawn or outside the local beta range */
    OT_SLIP_LOW_AIR = 4u,   /* inadequate axial speed or dynamic pressure */
    OT_SLIP_GAP = 8u,       /* no correction or elapsed-time credit */
    OT_SLIP_REPEAT = 16u,   /* repeated actuator sample, no new trim credit */
    OT_SLIP_RESIDUAL = 32u, /* previous signed yaw shortfall exceeds 50 N m */
    OT_SLIP_HELD = 64u,     /* integral update limited */
    OT_SLIP_LIMIT = 128u,   /* correction or combined heading-rate bound */
    OT_SLIP_SLEW = 256u     /* correction movement limited this frame */
};

typedef struct {
    uint32_t frame;
    unsigned started, active;
    double beta_rad, rate_error_rad_s;       /* filtered sideslip and uncommanded rate error */
    double integral_rad_s, correction_rad_s; /* after all limits */
} OtSlipHistory;

typedef struct {
    OtSlipHistory history;
    unsigned flags;
    double pressure_pa, weight;
    double pitch_rate_rad_s, coordinated_r_rad_s, measured_r_rad_s;
    double previous_yaw_residual_nm; /* requested minus allocated */
    double base_rad_s, output_rad_s; /* earth heading rates before and after correction */
} OtSlipReport;
#endif
