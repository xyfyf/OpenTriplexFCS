/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic emulator mailbox. No board startup, registers, clocks or I/O. */
#include "link11.h"
extern "C" {
uint8_t incoming[L11_SIZE],outgoing[L11_SIZE];
uint32_t outcome;
void reset_model(void){outcome=UINT32_MAX;}
void replay(void)
{
    L11Sample sample;
    outcome=l11_decode(incoming,L11_SIZE,L11_INPUT,12,37,610,
                       UINT64_C(0x104050607),&sample);
    if(outcome==L11_OK){
        for(unsigned i=0;i<4;i++)sample.field[i]=-sample.field[i];
        sample.frame++;
        sample.timestamp_ns+=L11_PERIOD_NS;
        if(!l11_encode(&sample,outgoing))outcome=UINT32_MAX;
    }
}
} // extern "C"
