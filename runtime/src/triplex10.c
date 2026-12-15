/* SPDX-License-Identifier: GPL-3.0-or-later
 * Five logical lanes share a host and actuator model. Simulation only. */
#include "triplex10.h"
#include "load10.h"
#include "transition10.h"
#include <math.h>
#include <string.h>

typedef struct {
    C10Estimate est;
    C10State next;
    Report8 report;
} Candidate;

static unsigned record(T10Run *s,T10Record *r,unsigned result)
{
    r->status=result;
    s->last=*r;
    s->journal[s->count%64u]=*r;
    if(s->count>=64u)s->wraps++;
    s->count++;
    s->terminal=result;
    return result;
}
bool t10_init(T10Run *s)
{
    if(!s)return false;
    memset(s,0,sizeof *s);
    if(!l10_startup()) {s->terminal=T10_BOOT;return false;}
    t10_plant_reset(&s->plant);
    s->allocator.profile=810;
    for(unsigned j=0;j<6;j++)s->allocator.prior[j]=s->plant.thrust[j];
    for(unsigned j=0;j<3;j++){
        o10_reset(&s->sensors[j],j);
        c10_reset(&s->laws[j]);
    }
    for(unsigned j=0;j<2;j++)b10_reset(&s->backup[j],j);
    e10_reset(&s->sink);
    g10_reset(&s->guard);
    s->started=true;
    return true;
}
static bool input_ok(const T10Input *in)
{
    if(in->failed_propulsors>63u||in->position_bias_mask>7u||
       in->corrupt_command_mask>7u||in->backup_faults>3u||
       !inside8(in->request.yaw,-6.283185307179586,6.283185307179586))return false;
    for(unsigned j=0;j<3;j++)
        if(!inside8(in->request.p[j],-5.,5.)||!inside8(in->disturbance[j],-10000,10000)||
           in->sensor_fault[j]>O10_DP_STALE)return false;
    return true;
}
/* Readback is an ideal synthetic measurement. Detect sustained shortfall
 * relative to the previous demand without access to the injected fault mask. */
static unsigned isolate(T10Run *s)
{
    unsigned mask=s->allocator.isolated;
    for(unsigned j=0;j<6;j++){
        double measured=s->plant.thrust[j],goal=s->allocator.prior[j];
        if(!inside8(measured,0.,10000.01))return 64;
        if(goal>1500.&&measured<.35*goal){
            if(s->misses[j]<8u)s->misses[j]++;
        } else s->misses[j]=0;
        if(s->misses[j]>=8u)mask|=1u<<j;
    }
    return mask;
}
static bool allocate_checked(const State8 *s,unsigned mask,const double demand[4],
                             bool corrupt,Report8 *r)
{
    Snapshot8 meta={0};
    meta.seq=s->next;
    meta.epoch=s->epoch+(mask!=s->isolated?1u:0u);
    meta.isolated=mask;
    for(unsigned j=0;j<6;j++)meta.cap[j]=10000.;
    Bounds8 box;
    if(!limits8(s,&meta,&box))return false;
    *r=(Report8){.seq=meta.seq,.epoch=meta.epoch,.isolated=mask};
    for(unsigned j=0;j<4;j++){
        if(!isfinite(demand[j]))return false;
        r->demand[j]=demand[j];
    }
    int n=t6_allocate(s->x,s->y,demand,s->prior,&box,r->proposal);
    if(n<=0||n>64)return false;
    r->iterations=(uint32_t)n;
    if(corrupt)r->proposal[0]+=400.;
    return check8(s,&meta,r);
}
static double disagreement(const Candidate *a,const Candidate *b)
{
    double cost=0,dot=0;
    for(unsigned k=0;k<4;k++)dot+=a->est.q[k]*b->est.q[k];
    if(!inside8(fabs(dot),.9998,1.000001))return -1;
    for(unsigned k=0;k<3;k++){
        if(fabs(a->est.p[k]-b->est.p[k])>.25 ||
           fabs(a->est.v[k]-b->est.v[k])>.14 ||
           fabs(a->est.omega[k]-b->est.omega[k])>.05)return -1;
    }
    for(unsigned k=0;k<6;k++){
        double delta=a->report.proposal[k]-b->report.proposal[k];
        if(!inside8(delta,-180.,180.))return -1;
        cost+=delta*delta;
    }
    return cost;
}
/* Every pair in the selected set must be compatible. Prefer a complete
 * vector from the medoid of a three-clique. Otherwise choose the closest
 * complete pair and the lower fixed source ID. Never vote per component. */
static unsigned choose(const Candidate c[3],unsigned valid,unsigned *votes)
{
    double score[3]={0},best=1e30;
    unsigned pairs=0,pick=3;
    *votes=0;
    for(unsigned i=0;i<3;i++)for(unsigned j=i+1;j<3;j++){
        unsigned pair=(1u<<i)|(1u<<j);
        if((valid&pair)!=pair)continue;
        double d=disagreement(&c[i],&c[j]);
        if(d<0)continue;
        score[i]+=d;score[j]+=d;pairs++;
        if(d<best){pick=i;*votes=pair;best=d;}
    }
    if(pairs==3){
        *votes=7u;
        pick=0;
        for(unsigned j=1;j<3;j++)if(score[j]<score[pick])pick=j;
    }
    return pick;
}
static bool read_primary(T10Run *s,const T10Input *in,unsigned id,double range,
                         Candidate *c,T10Record *r)
{
    const unsigned bit=1u<<id;
    C10Estimate *e=&c->est;
    if(!o10_step(&s->sensors[id],in->frame,&s->plant.body,in->sensor_fault[id],
                 e->p,e->v,e->q,e->omega))return false;
    if(in->position_bias_mask&bit)e->p[2]+=1.;
    r->range_residual[id]=e->p[2]-range;
    if(!inside8(r->range_residual[id],-.38,.38))return false;
    double demand[4];
    c->next=s->laws[id];
    if(!c10_step(&c->next,e,&in->request,s->last.unmet!=0,demand))return false;
    return allocate_checked(&s->allocator,r->isolated,demand,
                            (in->corrupt_command_mask&bit)!=0,&c->report);
}
static bool reserve(T10Run *s,const T10Input *in,T10Record *r,Report8 *proposal)
{
    double req[2][4]={{0}};
    for(unsigned j=0;j<2;j++){
        unsigned bit=1u<<j;
        if(b10_step(&s->backup[j],in->frame,&s->plant.body,
                    in->backup_faults&bit,req[j])) r->backup_ok|=bit;
    }
    if(r->backup_ok!=3)return false;
    for(unsigned k=0;k<4;k++)if(!inside8(req[0][k]-req[1][k],-100.,100.))return false;
    return allocate_checked(&s->allocator,r->isolated,req[0],false,proposal);
}
bool t10_power(const double thrust[6],double load[4])
{
    static const unsigned feeds[6][2]={{0,1},{0,2},{0,3},{2,3},{1,3},{1,2}};
    if(!thrust||!load)return false;
    double total[4]={0};
    for(unsigned j=0;j<6;j++){
        if(!inside8(thrust[j],0.,10000.01))return false;
        double ratio=thrust[j]/4000.;
        double half=100.*ratio*sqrt(ratio);
        for(unsigned k=0;k<2;k++)total[feeds[j][k]]+=half;
    }
    memcpy(load,total,sizeof total);
    return true;
}
unsigned t10_step(T10Run *s,const T10Input *in)
{
    if(!s||!s->started)return T10_BOOT;
    if(s->terminal)return s->terminal;
    T10Record r={.frame=s->allocator.next,.selected=5u};
    if(!in||!input_ok(in))return record(s,&r,T10_INPUT);
    if(in->frame!=r.frame)return record(s,&r,T10_SEQUENCE);
    /* The demo graph has no validated aerodynamic data. Stay in hover. */
    if(in->request_transition){
        r.transition_denied=tr10_permit_demo_transition()?2u:1u;
        /* 1 = no verified exit graph, 2 = dynamics unavailable even with a graph. */
    }
    r.isolated=isolate(s);
    if(r.isolated>63u||(r.isolated&(r.isolated-1u)))return record(s,&r,T10_ACTUATOR);
    /* Synthetic independent local height instrument, separately faultable.
     * It is not board-level evidence of independence. */
    double height=round(s->plant.body.p[2]*100.)*.01+in->height_check_bias;
    Report8 backup={0};
    bool b_ok=reserve(s,in,&r,&backup);
    /* If the range path is suspect, two healthy dissimilar input encodings
     * can supply a cross-check. Their common synthetic source is a limitation. */
    bool absent=in->height_check_lost||!inside8(height,-20,20);
    if(b_ok && fabs(s->backup[0].p[2]-s->backup[1].p[2])<.10){
        double reference=.5*(s->backup[0].p[2]+s->backup[1].p[2]);
        if(absent||fabs(reference-height)>.25){
            height=reference;
            r.height_substituted=1;
        }
    } else if(absent)return record(s,&r,T10_METROLOGY);
    Candidate c[3]={0};
    unsigned good_mask=0,waiting=s->quarantined;
    for(unsigned j=0;j<3;j++){
        unsigned bit=1u<<j;
        if(!read_primary(s,in,j,height,&c[j],&r)){
            s->quarantined|=bit;
            s->good[j]=0;
            continue;
        }
        good_mask|=bit;
    }
    /* Hold a recovering lane out of voting. Its shadow controller keeps
     * running. Recovery requires 20 consecutive matches to a healthy pair. */
    r.primary_ok=good_mask&~waiting;
    const unsigned healthy=r.primary_ok;
    for(unsigned j=0;j<3;j++)if((waiting&good_mask)&(1u<<j)){
        unsigned a=(j+1u)%3u,b=(j+2u)%3u;
        if(healthy!=(7u^(1u<<j)) || disagreement(&c[a],&c[b])<0 ||
           disagreement(&c[j],&c[a])<0 || disagreement(&c[j],&c[b])<0){
            s->good[j]=0;
        }else if(++s->good[j]>=20u){
            r.primary_ok|=1u<<j;
            s->quarantined&=~(1u<<j);
        }
    }
    unsigned pick=choose(c,r.primary_ok,&r.agreements);
    const Report8 *chosen;
    if(!s->backup_latched&&pick<3){
        chosen=&c[pick].report;
        r.authority=r.agreements;
        r.selected=pick;
    }else{
        if(!b_ok)return record(s,&r,T10_QUORUM);
        chosen=&backup;
        r.authority=24u;
        r.selected=3;
    }
    /* Four synthetic feeds. Check predicted load before staging commands.
     * The model assumes a fixed split across two feeds per motor. */
    G10Input sample=in->installation;
    for(unsigned j=0;j<4;j++)if(!inside8(sample.power_kw[j],0,2000))
        return record(s,&r,T10_INPUT);
    double expected[6],kw[4];
    for(unsigned j=0;j<6;j++)expected[j]=fmax(s->plant.thrust[j],chosen->proposal[j]);
    if(!t10_power(expected,kw))return record(s,&r,T10_INPUT);
    for(unsigned j=0;j<4;j++)sample.power_kw[j]+=kw[j];
    G10State guard=s->guard;
    r.guard_reason=g10_step(&guard,in->frame,&sample);
    if(r.guard_reason!=G10_OK)return record(s,&r,T10_GUARD);
    r.on_ground=guard.ground_confirmed?1u:0u;
    E10State sink=s->sink;
    double delivered[6];
    if(!e10_step(&sink,r.frame,r.authority,r.isolated,chosen->proposal,
                 in->endpoint_fault,delivered)){
        r.endpoint_reason=sink.reason;
        return record(s,&r,T10_OUTPUT);
    }
    r.permitted_epoch=sink.epoch;
    r.isolation_epoch=chosen->epoch;
    r.endpoint_mask=sink.accepted_mask;
    T10Plant next=s->plant;
    if(!t10_plant_step(&next,delivered,in->failed_propulsors,in->disturbance))
        return record(s,&r,T10_NUMERIC);
    /* Commit only after all six virtual endpoints and plant integration.
     * An error latches this simulation. Sensor histories are diagnostic. */
    s->plant=next;
    s->sink=sink;
    s->guard=guard;
    if(r.authority==24u){
        s->backup_latched=true;
        s->backup_ticks++;
    }else{
        for(unsigned j=0;j<3;j++)if(good_mask&(1u<<j))s->laws[j]=c[j].next;
    }
    s->allocator.next++;
    s->allocator.isolated=r.isolated;
    s->allocator.epoch=chosen->epoch;
    r.unmet=chosen->unmet;
    if(r.unmet)s->limited_ticks++;
    unsigned missing=0;
    for(unsigned j=0;j<3;j++)if(!(r.primary_ok&(1u<<j)))missing++;
    if(missing>s->peak_lanes_missing)s->peak_lanes_missing=missing;
    memcpy(s->allocator.prior,delivered,sizeof delivered);
    memcpy(r.delivered,delivered,sizeof delivered);
    memcpy(r.request,chosen->demand,sizeof r.request);
    return record(s,&r,T10_OK);
}

/* Same closed-loop callback is linked into the static cyclic executive and
 * the host test. A nonzero step, a moment pulse, and one dropped SPI read. */
static T10Run demonstration;
void t10_reset(void){(void)t10_init(&demonstration);}
int t10_tick(unsigned frame)
{
    T10Input u={.frame=frame};
    if(frame>=40u)u.request=(C10Target){{.3,-.2,-.4},.04};
    if(frame>=80u&&frame<100u)u.disturbance[0]=120.;
    if(frame==160u)u.sensor_fault[0]=O10_IMU_IO;
    return (int)t10_step(&demonstration,&u);
}
int t10_report(void)
{
    const T10Run *s=&demonstration;
    if(!s->started||s->terminal||s->count!=s->sink.committed||s->count==0)return 1;
    if(s->count>=400u&&(s->peak_lanes_missing!=1u||s->backup_ticks||
       s->plant.body.p[2]>-.1||s->plant.body.p[2]<-1.))return 2;
    return 0;
}
