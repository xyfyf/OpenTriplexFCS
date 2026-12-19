#include "consensus.h"
unsigned validate8(const State8 *s,const Snapshot8 *i,Bounds8 *box)
{
    if((s->profile!=610 && s->profile!=810)||!inside8(s->x,-.12,.12)||
       !inside8(s->y,-.10,.10)||i->valid!=1u) return T6_INPUT;
    if(i->seq!=s->next || i->now_us!=5000u*i->seq ||
       i->now_us-i->stamp_us>5000u) return T6_SEQUENCE;
    unsigned mask=i->isolated;
    if(mask>=64u || (mask&(mask-1u))!=0u || (mask&s->isolated)!=s->isolated ||
       i->epoch!=s->epoch+(unsigned)(s->isolated!=mask)) return T6_EPOCH;
    for(unsigned j=0;j<3;j++){
        if(!inside8(i->xyz[j],-100,100)||!inside8(i->vel[j],-50,50)||
           !inside8(i->rpy[j],-.55,.55)||!inside8(i->rates[j],-10,10)) return T6_INPUT;
    }
    if(!inside8(i->sn*i->sn+i->cs*i->cs,.999999,1.000001) ||
       !inside8(i->cs,.85,1.000001)) return T6_INPUT;
    /* Small-angle consistency check with the laboratory attitude source. */
    double z=i->rpy[2],u=z*z;
    double approx=z*(1.+u*(-1./6.+u*(1./120.-u/5040.)));
    if(!inside8(approx-i->sn,-1e-6,1e-6)) return T6_INPUT;
    return limits8(s,i,box)?T6_OK:T6_BOUNDS;
}
static unsigned evaluate(const State8 *s,const Snapshot8 *i,Report8 *r)
{
    Bounds8 box;
    unsigned status=validate8(s,i,&box);
    if(status!=T6_OK) return status;
    unsigned mask=i->isolated;
    r->seq=i->seq;
    r->epoch=i->epoch;
    r->isolated=mask;
    law8(s,i,r->demand);
    int n=t6_allocate(s->x,s->y,r->demand,s->prior,&box,r->proposal);
    if(n<=0) return T6_SOLVER;
    r->iterations=(uint32_t)n;
    return check8(s,i,r)?T6_OK:T6_MONITOR;
}
int t6_frame(State8 *s,const Snapshot8 *i,Report8 *r)
{
    if(!r) return T6_INPUT;
    *r=Report8{};
    r->status=(s&&i)?evaluate(s,i,r):static_cast<unsigned>(T6_INPUT);
    if(r->status!=T6_OK) return (int)r->status;
    /* Commit only to the simulator history. An unmet flag is not clearance. */
    s->next++;
    s->epoch=r->epoch;
    s->isolated=r->isolated;
    for(unsigned j=0;j<6;j++) s->prior[j]=r->proposal[j];
    return T6_OK;
}

