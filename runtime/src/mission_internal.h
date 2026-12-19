/* SPDX-License-Identifier: GPL-3.0-or-later
 * Internal seam for the mission supervisor and direct sensor tests. */
#ifndef MISSION_INTERNAL_H
#define MISSION_INTERNAL_H
#include "mission11.h"

typedef struct {
    F11Sense sense[3];
    F11Action action[3];
    F11Law next[3];
    unsigned measured;
    double reference[3], pitot[3];
} M11Candidates;

void m11_route(M11Run *s, M11Record *r);
unsigned m11_select_lane(M11Run *s, const M11Input *in, M11Candidates *c, M11Record *r,
                         const M11Network *link);
#endif
