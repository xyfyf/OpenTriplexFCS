/* SPDX-License-Identifier: GPL-3.0-or-later
 * Digital bench model. A drive is one observation, with zero, one or both
 * rising edges. The counters have no wall-time source of their own. */
#ifndef OT_GUARD12_H
#define OT_GUARD12_H

#include <stdbool.h>
#include <stdint.h>

enum {
    G12_RESET_N=1, G12_ARM=2, G12_POWER=4, G12_WD=8, G12_MON=16, G12_DONE=32,
    G12_REQ_A=64, G12_REQ_B=128, G12_TX=256, G12_CLOCK=512, G12_WCLOCK=1024,
    G12_ALL=2047
};
enum {
    G12_FAULT=1, G12_FRAME=2, G12_WINDOW=4, G12_QUAL=8, G12_GATE=16,
    G12_A=32, G12_B=64, G12_WFAULT=128
};
enum { G12_WAIT_LOW, G12_WAIT_ARM, G12_RUNNING, G12_LOCKED };
enum { G12_PERIOD=50, G12_FIRST=2, G12_LAST=31, G12_OPEN=32, G12_CLOSE=35 };

typedef struct {
    uint8_t mode, slot;
    bool mark, accepted, grant;
} G12Frame;
typedef struct {
    uint8_t mode, slot;
    bool window;
} G12Witness;
typedef struct {
    G12Frame fast;
    G12Witness independent;
} G12State;

#ifdef __cplusplus
extern "C" {
#endif
/* Start with zeroed storage. Active-low reset clears a trip. An observed
 * low ARM followed by a high ARM sample is required before each run. */
unsigned g12_drive(G12State *state, unsigned inputs);
#ifdef __cplusplus
}
#endif
#endif
