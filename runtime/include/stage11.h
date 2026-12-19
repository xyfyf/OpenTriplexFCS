/* SPDX-License-Identifier: GPL-3.0-or-later
 * One owner, two private SIL images. No I/O in either image. */
#ifndef STAGE11_H
#define STAGE11_H
#include "triplex10.h"
#include "link11.h"

typedef struct {
    T10Run image[2];
    unsigned active, epoch, profile, failure;
    bool open, initialized;
} S11Trial;
#ifdef __cplusplus
extern "C" {
#endif
bool s11_start(S11Trial *s, unsigned epoch, unsigned profile);
const T10Run *s11_current(const S11Trial *s);
const T10Run *s11_pending(const S11Trial *s);
bool s11_prepare(S11Trial *s, const T10Input *input, const V11Pair *sensors);
bool s11_sample(S11Trial *s, const L11Sample *sample, int32_t diagnostic[4]);
bool s11_commit(S11Trial *s, unsigned epoch, unsigned frame);
void s11_abort(S11Trial *s);
#ifdef __cplusplus
}
#endif
#endif
