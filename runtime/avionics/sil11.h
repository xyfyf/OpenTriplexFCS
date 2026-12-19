/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef SIL11_H
#define SIL11_H
#include "apex11.h"
#include "stage11.h"
/* Caller owns static storage. No implicit access to hardware. */
#ifdef __cplusplus
extern "C" {
#endif

P11Application p11_sil(S11Trial *state);

#ifdef __cplusplus
}
#endif
#endif
