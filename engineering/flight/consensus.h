#ifndef T6_SIL_CONSENSUS_H
#define T6_SIL_CONSENSUS_H
#include "frame.h"
/* Laboratory protocol. Each index is a fixed simulated port, never a network ID. */
enum {S9_ACCEPT=0,S9_STATE=1,S9_COMMAND=2,S9_ARGS=3};
typedef struct {
    uint32_t status, seq, valid_inputs, supporters;
    uint32_t reference, verified, matching, selected;
} Decision9;
#ifdef __cplusplus
extern "C" {
#endif
/* Testable split interface. Only the final function mutates simulator history. */
PORT int t9_prepare(const State8 *, const Snapshot8 [3], Report8 [3], Decision9 *);
PORT int t9_finish(State8 *, const Snapshot8 [3], const Report8 [3], Decision9 *);
PORT int t9_cycle(State8 *,const Snapshot8 [3],Report8 [3],Decision9 *);
unsigned validate8(const State8 *,const Snapshot8 *,Bounds8 *);
PORT uint32_t t9_height_gate(const State8 *, Snapshot8 [3],uint32_t,double);
PORT uint32_t t9_pressure_gate(const State8 *,Snapshot8 [3],uint32_t,const double [3]);
#ifdef __cplusplus
}
#endif
#endif

