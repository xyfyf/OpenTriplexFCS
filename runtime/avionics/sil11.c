/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sil11.h"

static bool start(void *state,unsigned epoch,unsigned profile)
{
    return s11_start(state,epoch,profile);
}
static bool prepare(void *state,const L11Sample *sample,int32_t diagnostic[4])
{
    return s11_sample(state,sample,diagnostic);
}
static bool commit(void *state,unsigned epoch,unsigned frame)
{
    return s11_commit(state,epoch,frame);
}
static void discard(void *state)
{
    s11_abort(state);
}
P11Application p11_sil(S11Trial *state)
{
    return (P11Application){state,start,prepare,commit,discard};
}
