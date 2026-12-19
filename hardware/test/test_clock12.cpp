/* SPDX-License-Identifier: GPL-3.0-or-later
 * Stop either or both time bases just before every possible sample. */
#include "guard12.h"
#include <assert.h>
#include <stdio.h>

constexpr unsigned HEALTH=G12_RESET_N|G12_POWER|G12_WD|G12_MON|G12_REQ_A|G12_REQ_B;
constexpr unsigned BOTH=G12_CLOCK|G12_WCLOCK;

static unsigned freeze(unsigned clocks,unsigned onset)
{
    G12State model={};
    assert(!g12_drive(&model,0));
    assert(!g12_drive(&model,HEALTH|BOTH));
    assert(!g12_drive(&model,HEALTH|BOTH|G12_ARM));
    unsigned done=0,observed=0,stale=0;
    for(unsigned k=0;k<300;k++){
        unsigned slot=k%50u;
        if(slot==20u)done^=G12_DONE;
        unsigned edges=k<onset?BOTH:(BOTH&~clocks);
        unsigned out=g12_drive(&model,HEALTH|done|edges);
        if(k<onset)assert(!!(out&G12_QUAL)==(slot>=32u&&slot<=34u));
        if((out&G12_QUAL)&&(slot<32u||slot>=35u))stale++;
        if(k>=onset+55u)observed|=out;
    }
    if(clocks!=BOTH){
        assert(!(observed&G12_QUAL));
        assert(observed&(clocks==G12_CLOCK?G12_WFAULT:G12_FAULT));
    }
    return stale;
}
int main(void)
{
    unsigned common=0;
    for(unsigned k=0;k<50;k++){
        assert(!freeze(G12_CLOCK,k));
        assert(!freeze(G12_WCLOCK,k));
        unsigned count=freeze(BOTH,k);
        assert(!!count==(k>=33u&&k<=35u));
        common+=!!count;
    }
    assert(common==3);
    printf("100 individual freezes inhibited. Joint freeze stale-high on %u of 50 phase offsets.\n",common);
    return 0;
}
