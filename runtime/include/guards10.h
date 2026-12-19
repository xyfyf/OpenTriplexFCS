/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic 5 ms monitor inputs only. No output to hardware. */
#ifndef T10_GUARDS10_H
#define T10_GUARDS10_H
#include <stdbool.h>

enum G10Reason {
    G10_OK, G10_ARGUMENT, G10_SEQUENCE, G10_POWER, G10_PEAK,
    G10_TRAVEL, G10_DIFFERENTIAL, G10_REVERSE, G10_GROUND_INPUT
};
enum { G10_PEAK_FRAMES = 400, G10_COOL_FRAMES = 4, G10_GROUND_FRAMES = 100 };

typedef struct {
    double power_kw[4], tilt[6], tilt_command[6];
    unsigned ground_mask;
    bool pilot_idle;
} G10Input;

typedef struct {
    unsigned next, reason, bad_index;
    unsigned peak_frames[4], cool_frames[4], ground_frames;
    double previous[6], progress[6];
    int direction[6];
    bool ground_confirmed, initialized, latched;
} G10State;

#ifdef __cplusplus
extern "C" {
#endif
void g10_reset(G10State *s);
unsigned g10_step(G10State *s, unsigned frame, const G10Input *input);
#ifdef __cplusplus
}
#endif
#endif
