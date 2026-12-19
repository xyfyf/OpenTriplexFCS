/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Compare complete proposals in physical units. No plant access. */
#ifndef VOTE11_H
#define VOTE11_H
#include "flight11.h"
enum { M11_NONE = 3 };
typedef struct {
    F11Actuators command;
    C10Estimate nav;
    double density, speed;
} M11Offer;
typedef struct {
    unsigned observed, votes, selected, pairs;
} M11Ballot;
#ifdef __cplusplus
extern "C" {
#endif
bool m11_pick(const M11Offer offers[3], unsigned observed, M11Ballot *ballot);
bool m11_offer_valid(const M11Offer *offer);
bool m11_commands_equal(const F11Actuators *a, const F11Actuators *b);
#ifdef __cplusplus
}
#endif
#endif
