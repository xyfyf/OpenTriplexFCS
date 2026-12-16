/* SPDX-License-Identifier: GPL-3.0-or-later
 * One synthetic flight frame per schedule. No network, OS or device access.
 * All sources release together. Each path has three parallel ingress links
 * and either ten concurrent output queues or one serial replication queue.
 * The wire charge is a research assumption, not a fieldbus specification. */
#include "cases12.h"
#include <assert.h>
#include <stdio.h>

enum { WIRE_BYTES=N12_BYTES+8+14+4+4+12 };
enum { BOTH, REVERSE_B, A_ONLY, END9 };
static const char *plan_name(unsigned plan)
{
    switch(plan){
    case BOTH: return "same";
    case REVERSE_B: return "reverse";
    case A_ONLY: return "a-only";
    case END9: return "end9";
    default: return "invalid";
    }
}

/* Assume a tagged frame with a reserved gap. Charge the entire slot,
 * including its gap, at both hops. Round the final age up, just once. */
static unsigned age(unsigned mbps,unsigned fixed,unsigned ahead,unsigned rank)
{
    assert(mbps>=10u&&mbps<=1000u&&fixed<=110u&&ahead<=3084u&&rank>=1u&&rank<=30u);
    unsigned bits=(ahead+(1u+rank)*WIRE_BYTES)*8u;
    return fixed+(bits+mbps-1u)/mbps;
}

static void run(unsigned serial,unsigned mbps,unsigned fixed,unsigned blocked,unsigned plan)
{
    S12Case clean;
    M11Input in;
    B12Faults f;
    B12Run model;
    assert(s12_lookup("nominal",&clean)&&s12_stimulus(&clean,0,&in,&f));
    assert(b12_init(&model,&in.world,1));
    unsigned best=UINT16_MAX,worst=0;
    for(unsigned p=0;p<N12_PATHS;p++){
        f.delay_us[p]=0;
        if(p&&plan==A_ONLY){f.silence[p]=7;continue;}
        bool reverse=p&&plan==REVERSE_B;
        for(unsigned dest=0;dest<N12_ENDS;dest++){
            unsigned prefix=serial?(reverse?N12_ENDS-1u-dest:dest)*N12_LANES:0u;
            unsigned busy=(plan==END9&&dest!=9u)?0u:blocked;
            for(unsigned src=0;src<N12_LANES;src++){
                unsigned rank=prefix+(reverse?N12_LANES-src:src+1u);
                unsigned value=age(mbps,fixed,busy,rank);
                assert(value<=UINT16_MAX);
                f.queued_us[dest][p][src]=(uint16_t)value;
                if(value<best)best=value;
                if(value>worst)worst=value;
            }
        }
    }
    unsigned status=b12_step(&model,&in,&f);
    const B12Report *r=&model.report;
    assert(r->proposals==7&&r->permits[0]==7&&r->permits[1]==7);
    assert(status==B12_OK||status==B12_NO_PAIR||status==B12_SPLIT);
    assert(r->committed==(status==B12_OK));
    assert(model.fabric.commits==(unsigned)r->committed);
    assert(r->accepted+r->lost+r->rejected[N12_TIME]==60u);
    assert((r->destinations|r->no_pair)==1023u&&!(r->destinations&r->no_pair));
    unsigned vote=r->committed?model.flight.last.votes:0u;
    printf("%s,%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%s,%u",
           serial?"serial":"parallel",plan_name(plan),mbps,fixed,blocked,best,worst,
           r->accepted,r->lost,r->rejected[N12_TIME],r->destinations,r->no_pair,
           r->disagreement,b12_reason(status),vote);
    for(unsigned i=0;i<N12_ENDS;i++)printf(",%u",r->observed[i]);
    putchar(10);
}

int main(int argc,char **argv)
{
    (void)argv;
    if(argc!=1)return 2;
    const unsigned rates[]={10,50,100,250,1000};
    const unsigned fixed[]={10,100,110};
    const unsigned blockers[]={0,1200,1542,3084};
    assert(WIRE_BYTES==314u);
    assert(age(100,100,0,3)==201u&&age(100,100,0,2)==176u);
    puts("fanout,paths,mbps,fixed_us,ahead_bytes,min_us,max_us,accepted,lost,late,ready_ends,"
         "no_pair_ends,split_ends,stage,vote_mask,end0,end1,end2,end3,end4,end5,end6,end7,end8,end9");
    for(unsigned serial=0;serial<=1;serial++)
        for(unsigned plan=BOTH;plan<=END9;plan++)
            for(unsigned i=0;i<sizeof rates/sizeof *rates;i++)
                for(unsigned j=0;j<sizeof fixed/sizeof *fixed;j++)
                    for(unsigned k=0;k<sizeof blockers/sizeof *blockers;k++)
                        run(serial,rates[i],fixed[j],blockers[k],plan);
    return fflush(stdout)||ferror(stdout)?4:0;
}
