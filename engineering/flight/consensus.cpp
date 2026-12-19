#include "consensus.h"
/* State preselection and whole-proposal agreement for the offline simulator.
   All ports share a CPU, memory, clock, physical model and algorithm here. */
static double sq(double a){return a*a;}
static double distance9(const Snapshot8 *a,const Snapshot8 *b)
{
    if(a->epoch!=b->epoch||a->isolated!=b->isolated||
       a->stamp_us!=b->stamp_us) return -1;
    for(unsigned j=0;j<6;j++) if(a->cap[j]!=b->cap[j]) return -1;
    double score=0;
    for(unsigned j=0;j<3;j++){
        double p=(a->xyz[j]-b->xyz[j])/.20;
        double v=(a->vel[j]-b->vel[j])/.10;
        double ang=(a->rpy[j]-b->rpy[j])/.02;
        double rate=(a->rates[j]-b->rates[j])/.05;
        if(!inside8(p,-1,1)||!inside8(v,-1,1)||!inside8(ang,-1,1)||
           !inside8(rate,-1,1)) return -1;
        score+=sq(p)+sq(v)+sq(ang)+sq(rate);
    }
    return score;
}
static bool select9(const State8 *s,const Snapshot8 in[3],Decision9 *d)
{
    *d=Decision9{.status=S9_STATE,.seq=s->next,.reference=3,.selected=3};
    for(unsigned j=0;j<3;j++){
        Bounds8 box;
        if(validate8(s,&in[j],&box)==T6_OK) d->valid_inputs|=1u<<j;
    }
    unsigned best=0;
    double cost=0;
    for(unsigned j=0;j<3;j++) if(d->valid_inputs&(1u<<j)){
        unsigned support=0,n=0;
        double diff=0;
        for(unsigned k=0;k<3;k++) if(d->valid_inputs&(1u<<k)){
            double delta=distance9(&in[j],&in[k]);
            if(delta>=0){ support|=1u<<k; n++; diff+=delta; }
        }
        if(n>=2 && (n>best || (n==best && diff<cost))){
            d->supporters=support; d->reference=j; best=n; cost=diff;
        }
    }
    return best>=2;
}
int t9_prepare(const State8 *s,const Snapshot8 in[3],Report8 r[3],Decision9 *d)
{
    if(!s||!in||!r||!d) return S9_ARGS;
    for(unsigned j=0;j<3;j++)r[j]=Report8{.status=T6_INPUT};
    if(!select9(s,in,d))return S9_STATE;
    d->status=S9_COMMAND;
    for(unsigned j=0;j<3;j++) if(d->supporters&(1u<<j)){
        State8 shadow=*s;
        (void)t6_frame(&shadow,&in[d->reference],&r[j]);
    }
    return S9_ACCEPT; /* prepared, not committed */
}
static bool verified(const State8 *s,const Snapshot8 *a,const Report8 *r)
{
    if(r->status || r->iterations==0 || r->iterations>64) return false;
    double demand[4];
    law8(s,a,demand);
    Report8 local=*r;
    if(!check8(s,a,&local)||r->unmet!=local.unmet) return false;
    for(unsigned j=0;j<4;j++)
        if(r->demand[j]!=demand[j]||r->residual[j]!=local.residual[j])return false;
    return true;
}
static bool same(const Report8 *a,const Report8 *b)
{
    if(a->unmet!=b->unmet) return false;
    for(unsigned i=0;i<6;i++) if(a->proposal[i]!=b->proposal[i])return false;
    return true;
}
int t9_finish(State8 *s,const Snapshot8 in[3],const Report8 r[3],Decision9 *d)
{
    if(!s||!in||!r||!d)return S9_ARGS;
    if(!select9(s,in,d))return S9_STATE;
    d->status=S9_COMMAND;
    for(unsigned j=0;j<3;j++)
        if((d->supporters&(1u<<j))&&verified(s,&in[d->reference],&r[j]))
            d->verified|=1u<<j;
    for(unsigned j=0;j<3;j++) if(d->verified&(1u<<j)){
        unsigned votes=0;
        for(unsigned k=0;k<3;k++) if((d->verified&(1u<<k)) && same(&r[j],&r[k])) votes|=1u<<k;
        if((votes&(votes-1u))!=0u){
            State8 next=*s;
            next.next++;
            next.epoch=r[j].epoch; next.isolated=r[j].isolated;
            for(unsigned k=0;k<6;k++)next.prior[k]=r[j].proposal[k];
            d->matching=votes; d->selected=j; d->status=S9_ACCEPT;
            *s=next;
            return S9_ACCEPT;
        }
    }
    return S9_COMMAND;
}
int t9_cycle(State8 *s,const Snapshot8 in[3],Report8 r[3],Decision9 *d)
{
    int result=t9_prepare(s,in,r,d);
    return result==S9_ACCEPT?t9_finish(s,in,r,d):result;
}
