/* SPDX-License-Identifier: GPL-3.0-or-later
 * Short-window horizontal velocity consistency check for a synthetic
 * side-force measurement path. Inputs in SI, N/E order, 200 Hz. */
#ifndef DRIFT11_H
#define DRIFT11_H
#include <stdbool.h>

typedef struct {
    double previous[2], delta[2][2], anchor[2][2], error;
    unsigned next, mismatch;
    bool invalid;
} D11State;

/* Start at frame zero with a zero-initialized object. False is latched. */
#ifdef __cplusplus
extern "C" {
#endif
bool d11_consistent(D11State *state,unsigned frame,const double ne_velocity[2],
                    const double ne_acceleration[2]);
#ifdef __cplusplus
}
#endif
#endif
