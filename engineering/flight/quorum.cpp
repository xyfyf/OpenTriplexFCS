#include "frame.h"
/* Central SIL only. Fixed lane identity by array index; no network assumptions. */
static bool match(const Snapshot8 *a,const Snapshot8 *b,const Report8 *r,const Report8 *s,bool output)
{
    if(r->status||s->status||r->epoch!=s->epoch||r->seq!=s->seq||
       r->isolated!=s->isolated) return false;
    for(unsigned j=0;j<3;j++) {
        if(!inside8(a->xyz[j]-b->xyz[j],-.20,.20)||
           !inside8(a->vel[j]-b->vel[j],-.10,.10)||
           !inside8(a->rpy[j]-b->rpy[j],-.02,.02)||
           !inside8(a->rates[j]-b->rates[j],-.05,.05)) return false;
    }
    for(unsigned j=0;j<6;j++)
        if(a->cap[j]!=b->cap[j] || (output && !inside8(r->proposal[j]-s->proposal[j],-95,95)))
            return false;
    return true;
}
static int vote(State8 *history,const Snapshot8 in[3],Report8 reports[3],bool output)
{
    if(!history||!in||!reports) return -1;
    State8 next[3];
    for(unsigned k=0;k<3;k++){
        next[k]=*history;
        (void)t6_frame(&next[k],&in[k],&reports[k]);
    }
    bool ab=match(in,in+1,reports,reports+1,output);
    bool ac=match(in,in+2,reports,reports+2,output);
    bool bc=match(in+1,in+2,reports+1,reports+2,output);
    int j=-1;
    if(ab&&ac) j=0;
    else if(ab&&bc) j=1;
    else if(ac&&bc) j=2;
    else if(ab||ac) j=0;
    else if(bc) j=1;
    if(j>=0) *history=next[j];
    return j;
}
/* Baseline: compare the complete thrust vector as well as the state. */
int t6_triplex(State8 *s,const Snapshot8 in[3],Report8 out[3]){
    return vote(s,in,out,true);
}
/* Experimental navigation selection. Compare only states and capability.
   No independent command majority. Not an actuator authorization. */
int t6_nav_select(State8 *s,const Snapshot8 in[3],Report8 out[3]){
    return vote(s,in,out,false);
}
