/* Pure table tests. No plant, physical sensors or actuators. */
#include "transition10.h"
#include <stdio.h>

#define CHECK(c) do { if(!(c)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#c); return 1; } } while(0)

static Tr10Edge edge(unsigned from,unsigned to,uint32_t kw,uint32_t kj,uint32_t cm)
{
    Tr10Edge e={.from=from,.to=to,.aero_known_mask=TR10_ALL,.allowed_mask=TR10_ALL};
    for(unsigned f=0;f<TR10_FAILURES;f++) {
        e.peak_kw[f]=kw;
        e.energy_kj[f]=kj;
        e.loss_cm[f]=cm;
    }
    return e;
}
static Tr10Plan base(void)
{
    Tr10Plan p={.nodes=4,.edges=3,.reserve_kj=10,.reserve_cm=10};
    for(unsigned n=0;n<4u;n++) {
        p.node[n].known_mask=TR10_ALL;
        if(n>=2u) { p.node[n].terminal=true; p.node[n].exit_mask=TR10_ALL; }
        else for(unsigned f=0;f<TR10_FAILURES;f++)
            p.node[n].after_loss[f]=(Tr10Budget){50,100,100};
    }
    p.edge[0]=edge(0,1,50,20,20);
    p.edge[1]=edge(1,2,40,60,10);
    p.edge[2]=edge(1,3,50,10,60);
    return p;
}
static int paths(void)
{
    Tr10Plan p=base();
    Tr10Report r;
    CHECK(tr10_evaluate(&p,&r) && r.reason==TR10_PASS && r.evaluated==12u);
    for(unsigned f=0;f<TR10_FAILURES;f++) {
        p=base();
        /* Each budget pair fits exactly one of the two exits. */
        p.node[0].after_loss[f]=(Tr10Budget){50,90,40};
        CHECK(tr10_evaluate(&p,&r));
        p.node[0].after_loss[f]=(Tr10Budget){50,40,90};
        CHECK(tr10_evaluate(&p,&r));
        /* Independent scalar minima would accept a nonexistent path. */
        p.node[0].after_loss[f]=(Tr10Budget){50,40,40};
        CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_NO_EXIT && r.node==0u && r.failure==f);
        p.node[0].after_loss[f]=(Tr10Budget){50,89,40};
        CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_NO_EXIT);
        p.node[0].after_loss[f]=(Tr10Budget){50,40,89};
        CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_NO_EXIT);
        p=base(); p.edge[0].peak_kw[f]++;
        CHECK(!tr10_evaluate(&p,&r) && r.node==0u && r.failure==f);
        p=base(); p.node[1].after_loss[f].power_kw=39;
        CHECK(!tr10_evaluate(&p,&r) && r.node==1u && r.failure==f);
        p=base(); p.edge[0].allowed_mask&=~(1u<<f);
        CHECK(!tr10_evaluate(&p,&r) && r.node==0u && r.failure==f);
        p=base(); p.node[2].exit_mask&=~(1u<<f);
        CHECK(tr10_evaluate(&p,&r));
        p.node[3].exit_mask&=~(1u<<f);
        CHECK(!tr10_evaluate(&p,&r) && r.node==1u && r.failure==f);
        p=base(); p.edge[2].aero_known_mask&=~(1u<<f);
        CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_UNKNOWN && r.failure==f && r.edge==2u);
        p=base(); p.node[1].known_mask&=~(1u<<f);
        CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_UNKNOWN && r.failure==f);
        p=base(); p.edge[3]=edge(1,0,1,1,0); p.edges++;
        p.edge[3].allowed_mask=1u<<f;
        CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_CYCLE && r.failure==f);
    }
    return 0;
}
static int robustness(void)
{
    Tr10Plan p=base();
    Tr10Report r;
    CHECK(!tr10_permit_demo_transition());
    CHECK(!tr10_evaluate(NULL,&r) && r.reason==TR10_FORMAT);
    CHECK(!tr10_evaluate(&p,NULL));
    p.nodes=TR10_NODES+1u; CHECK(!tr10_evaluate(&p,&r));
    p=base(); p.edges=TR10_EDGES+1u; CHECK(!tr10_evaluate(&p,&r));
    p=base(); p.edge[1].to=p.nodes; CHECK(!tr10_evaluate(&p,&r));
    p=base(); p.edge[1].from=2; CHECK(!tr10_evaluate(&p,&r));
    p=base(); p.edge[1].to=1; CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_CYCLE);
    p=base(); p.edge[1].allowed_mask=64; CHECK(!tr10_evaluate(&p,&r));
    p=base(); p.edge[2].energy_kj[1]=0; CHECK(!tr10_evaluate(&p,&r));
    p=base(); p.reserve_cm=0; CHECK(!tr10_evaluate(&p,&r));
    p=base(); p.edge[0].energy_kj[4]=UINT32_MAX;
    CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_NO_EXIT);
    p=base(); p.edge[0].loss_cm[5]=UINT32_MAX;
    CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_NO_EXIT);
    p=base(); p.edges=0;
    CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_NO_EXIT);
    /* A disconnected planning point must still have an exit. */
    p=base(); p.edge[0].to=2; p.edges=1;
    CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_NO_EXIT && r.node==1u);
    p=base(); p.edges=TR10_LABELS+1u; p.nodes=2;
    p.node[1]=p.node[2];
    for(unsigned j=0;j<p.edges;j++) p.edge[j]=edge(0,1,25,j+1u,40u-j);
    CHECK(!tr10_evaluate(&p,&r) && r.reason==TR10_FRONTIER_FULL);
    p.edges=TR10_LABELS;
    CHECK(tr10_evaluate(&p,&r));
    p.edges=TR10_EDGES;
    for(unsigned j=0;j<p.edges;j++) p.edge[j]=edge(0,1,25,40u-j,40u-j);
    CHECK(tr10_evaluate(&p,&r));
    return 0;
}
int main(void)
{
    CHECK(paths()==0);
    CHECK(robustness()==0);
    puts("transition10: six single failures, joint resource bounds, cycle and capacity checks passed. Demo transition denied.");
    return 0;
}
