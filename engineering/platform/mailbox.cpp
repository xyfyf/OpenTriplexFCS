#include "consensus.h"

extern "C" {
/* Synthetic big endian mailbox. No physical register mapping. */
State8 state8;
Snapshot8 snapshot8;
Report8 report8;
static_assert(sizeof(State8)==80 && sizeof(Snapshot8)==184 && sizeof(Report8)==136,"ABI mismatch");
void reset_model(void) { state8=State8{}; }
void step_model(void) { (void)t6_frame(&state8,&snapshot8,&report8); }
Snapshot8 lanes9[3];
Report8 outputs9[3];
Decision9 decision9;
void step9(void){(void)t9_cycle(&state8,lanes9,outputs9,&decision9);}
}
