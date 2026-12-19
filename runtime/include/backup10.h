/* Independent of the primary state. Offline synthetic hover study only. */
#ifndef T6_BACKUP10_H
#define T6_BACKUP10_H
#include "observe10.h"

typedef struct {
    uint32_t tag, rng;
    unsigned lane, next;
    double p[3], v[3], rpy[3], rate[3];
    bool ready, failed;
} B10State;

/* Two instances, lanes 0 and 1. Start both at frame zero. No real I/O.
   Nonzero fault or invalid input rejects the frame and latches the lane.
   On success demand = [upward thrust N, roll, pitch, yaw moments N m].
   On failure the caller must discard the untouched output buffer. */
#ifdef __cplusplus
extern "C" {
#endif
void b10_reset(B10State *s,unsigned lane);
bool b10_step(B10State *s,unsigned frame,const O10Truth *truth,unsigned fault,
              double demand[4]);
#ifdef __cplusplus
}
#endif
#endif
