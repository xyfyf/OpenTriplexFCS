/* SPDX-License-Identifier: GPL-3.0-or-later
 * In-memory restart experiment. Durability and counter independence are assumptions. */
#ifndef EPOCH11_H
#define EPOCH11_H
#include "apex11.h"
#ifdef __cplusplus
extern "C" {
#endif

enum { E11_BYTES=24 };
typedef struct { uint8_t bytes[2][E11_BYTES]; } E11Bank;
enum E11Result { E11_OK, E11_ARGUMENT, E11_STALE, E11_TORN, E11_ADVANCE, E11_READBACK, E11_SKIPPED };
typedef bool (*E11Advance)(void *context,unsigned expected,unsigned desired,unsigned *observed);
/* On success only, set the epoch fields of a caller-prepared plan. A reset
 * after a successful counter advance consumes that epoch even on failure. */
unsigned e11_reserve(P11Plan *plan,E11Bank *bank,unsigned owner,unsigned floor_epoch,
                     unsigned bytes,E11Advance advance,void *context);

#ifdef __cplusplus
}
#endif
#endif
