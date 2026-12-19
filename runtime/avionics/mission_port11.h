/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef MISSION_PORT11_H
#define MISSION_PORT11_H
#include "apex11.h"
#include "mission11.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    P11_PROFILE_NOMINAL=611, P11_PROFILE_AIR, P11_PROFILE_HEIGHT,
    P11_PROFILE_JAM, P11_PROFILE_LOSS, P11_PROFILE_SUPPLY,
    P11_PROFILE_PAIR, P11_PROFILE_SILENT, P11_PROFILE_HEIGHT_ALL,
    P11_PROFILE_TURN, P11_PROFILE_RETAIN, P11_PROFILE_NO_EXIT
};
typedef struct {
    M11Run image[2];
    unsigned active,epoch,profile;
    bool staged,initialized;
} P11Mission;
/* Simulation-only scenarios. INPUT carries a zero-payload frame permit.
 * No external process can supply an effector vector through this adapter. */
P11Application p11_mission(P11Mission *state);
const M11Run *p11_live(const P11Mission *state);

#ifdef __cplusplus
}
#endif
#endif
