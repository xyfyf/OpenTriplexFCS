/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef OT_APP12_H
#define OT_APP12_H
#include "cases12.h"
#include "apex11.h"

enum { A12_FIRST_PROFILE=1200 };
typedef struct {
    B12Run bank[2];
    S12Case scenario;
    B12Report attempt;
    unsigned active, profile, epoch;
    bool initialized, pending, inhibited;
} A12App;

#ifdef __cplusplus
extern "C" {
#endif
P11Application a12_application(A12App *app);
const B12Run *a12_live(const A12App *app);
#ifdef __cplusplus
}
#endif
#endif
