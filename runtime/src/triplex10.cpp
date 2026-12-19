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
static bool initialize(T10Run *s,bool matches)
{
    if(!s)return false;
    memset(s,0,sizeof *s);
    if(!matches) {s->terminal=T10_BOOT;return false;}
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
    v11_reset(&s->vertical);
    s->started=true;
    return true;
}
bool t10_init(T10Run *s)
{
    return initialize(s,l10_startup());
}
bool t10_init_from_stores(T10Run *s,const L10Triplex *stores,
                          uint32_t planned,L10Review *review)
{
    L10Review result=l10_review(stores,planned);
    if(review)*review=result;
    return initialize(s,result.matches);
}
static bool input_ok(const T10Input *in)
{
    if(in->failed_propulsors>63u||in->position_bias_mask>7u||
       in->corrupt_command_mask>7u||in->backup_faults>3u||
       !inside8(in->request.yaw,-6.283185307179586,6.283185307179586))return false;
    for(unsigned j=0;j<3;j++)
        if(!inside8(in->request.p[j],-5.,5.)||!inside8(in->disturbance[j],-10000,10000)||
           !inside8(in->datum_shift[j],-3.,3.)||!inside8(in->extra_down_bias[j],-10.,10.)||
           !inside8(in->extra_rate_bias[j],-2.,2.)||in->sensor_fault[j]>O10_DP_STALE)return false;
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
    Snapshot8 meta={};
    meta.seq=s->next;
    meta.epoch=s->epoch+(mask!=s->isolated?1u:0u);
    meta.isolated=mask;
    for(unsigned j=0;j<6;j++)meta.cap[j]=10000.;
    Bounds8 box;
    if(!limits8(s,&meta,&box))return false;
    *r=Report8{.seq=meta.seq,.epoch=meta.epoch,.isolated=mask};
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
    double score[3]={},best=1e30;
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
static bool read_primary(T10Run *s,const T10Input *in,unsigned id,Candidate *c)
{
    C10Estimate *e=&c->est;
    O10Truth stimulus=s->plant.body;
    const double *q=stimulus.q;
    stimulus.p[2]+=in->datum_shift[0];
    stimulus.v[2]+=in->datum_shift[1];
    double a=in->datum_shift[2];
    stimulus.specific_force[0]+=2.*a*(q[1]*q[3]-q[0]*q[2]);
    stimulus.specific_force[1]+=2.*a*(q[2]*q[3]+q[0]*q[1]);
    stimulus.specific_force[2]+=a*(1.-2.*(q[1]*q[1]+q[2]*q[2]));
    if(!o10_step(&s->sensors[id],in->frame,&stimulus,in->sensor_fault[id],
                 e->p,e->v,e->q,e->omega))return false;
    if(in->position_bias_mask&(1u<<id))e->p[2]+=1.;
    e->p[2]+=in->extra_down_bias[id];
    e->v[2]+=in->extra_rate_bias[id];
    return true;
}
static bool compute_primary(T10Run *s,const T10Input *in,unsigned id,double range,
                            Candidate *c,T10Record *r)
{
    const unsigned bit=1u<<id;
    C10Estimate *e=&c->est;
    r->range_residual[id]=e->p[2]-range;
    if(!inside8(r->range_residual[id],-.38,.38))return false;
    double demand[4];
    c->next=s->laws[id];
#if T10_TRACK_PUBLICATION
    /* Reference the last published wrench before allocation. Limiting about
     * each lane's private history can violate the slew bound on a switch. */
    if(r->frame&&!s->backup_latched)
        memcpy(c->next.previous,s->last.request,sizeof c->next.previous);
#endif
#if defined(OT_RATE_PID) && OT_RATE_PID
    ot_rate_frame(&c->next.rate,in->frame);
#endif
    if(!c10_step(&c->next,e,&in->request,s->last.unmet!=0,demand))return false;
    if(!allocate_checked(&s->allocator,r->isolated,demand,
                         (in->corrupt_command_mask&bit)!=0,&c->report))return false;
#if defined(OT_RATE_PID) && OT_RATE_PID
    /* check8 reports allocated minus limited demand. Combine with the
     * local magnitude/slew deficit before deciding this lane's integral. */
    const double inertia[3]={4800.,6200.,8700.};
    double shortfall[3];
    for(unsigned j=0;j<3;++j)
        shortfall[j]=c->next.rate.shortfall[j]-c->report.residual[j+1]/inertia[j];
    if(!ot_rate_feedback(&c->next.rate,shortfall))return false;
#endif
    return true;
}
static bool reserve(T10Run *s,const T10Input *in,T10Record *r,Report8 *proposal)
{
    double req[2][4]={{}};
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
    double total[4]={};
    for(unsigned j=0;j<6;j++){
        if(!inside8(thrust[j],0.,10000.01))return false;
        double ratio=thrust[j]/4000.;
        double half=100.*ratio*sqrt(ratio);
        for(unsigned k=0;k<2;k++)total[feeds[j][k]]+=half;
    }
    memcpy(load,total,sizeof total);
    return true;
}
static unsigned reject_vertical(T10Run *s,T10Record *r,unsigned reason)
{
    r->vertical_fault=reason;
    return record(s,r,T11_VERTICAL);
}
static unsigned evaluate(T10Run *s,const T10Input *in,bool guarded,const V11Pair *pair,
                         const Z11Input *pad,unsigned pad_mode)
{
    if(!s||!s->started)return T10_BOOT;
    if(s->terminal)return s->terminal;
    T10Record r={.frame=s->allocator.next,.selected=5u};
    if(!in||!input_ok(in))return record(s,&r,T10_INPUT);
    if(in->frame!=r.frame)return record(s,&r,T10_SEQUENCE);
    if(!r.frame)s->guarded=guarded;
    if(guarded!=s->guarded)return reject_vertical(s,&r,V11_SEQUENCE);
    if(guarded){
        unsigned reason=v11_observe(&s->vertical,r.frame,pair);
        r.independent_down=s->vertical.integral_m;
        r.witness_residual=s->vertical.residual_m;
        if(reason)return reject_vertical(s,&r,reason);
    }
    if(pad_mode||s->pad.initialized){
        if(!r.frame&&!z11_reset(&s->pad,pad_mode))r.pad_fault=Z11_ORDER;
        if(!s->pad.initialized||s->pad.mode!=pad_mode||!guarded||!pair||!pad)r.pad_fault=Z11_ORDER;
        if(!r.pad_fault&&(in->request_transition||in->backup_faults!=3u||
           fabs(in->request.p[2])>1.2||hypot(in->request.p[0],in->request.p[1])>1.5))
            r.pad_fault=Z11_BOUNDS;
        if(!r.pad_fault)r.pad_fault=z11_update(&s->pad,r.frame,pad,pair->local_down_m.value);
        r.pad_conflict=s->pad.first_plus_one?1u:0u;
        if(r.pad_fault)return record(s,&r,T11_PAD);
        r.pad_lock=pad_mode==Z11_LOCK?1u:0u;
    }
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
    Report8 backup={};
    bool b_ok=reserve(s,in,&r,&backup);
    /* If the range path is suspect, two healthy dissimilar input encodings
     * can supply a cross-check. Their common synthetic source is a limitation. */
    bool absent=in->height_check_lost||!inside8(height,-20,20);
    Candidate c[3]={};
    unsigned measured=0;
    double raw[4]={0.,0.,0.,height},rates[3]={};
    for(unsigned j=0;j<3;j++)if(read_primary(s,in,j,&c[j])){
        measured|=1u<<j;
        raw[j]=c[j].est.p[2];
        rates[j]=c[j].est.v[2];
    }
    unsigned inhibit=0;
    if(guarded){
        unsigned reason=v11_compare(&s->vertical,raw,rates,measured|(absent?0u:8u));
        if(reason)return reject_vertical(s,&r,reason);
        double accel[3]={};
        unsigned imu=0;
        for(unsigned j=0;j<3;j++)if(o11_down_accel(s->sensors+j,accel+j))imu|=1u<<j;
        reason=v11_motion(&s->vertical,accel,imu);
        if(reason)return reject_vertical(s,&r,reason);
        r.suspect_down=s->vertical.latched;
        /* Exclude a backup command if either independent observer also
         * disagrees with the monitored vertical reference. */
        for(unsigned i=0;i<2;i++)if((r.backup_ok&(1u<<i))&&
           !(fabs(s->backup[i].p[2]-r.independent_down)<=.10)){
            r.backup_ok&=~(1u<<i);
            b_ok=false;
        }
        if(s->vertical.lost&&(absent||(r.suspect_down&8u)||s->conditioned))
            return reject_vertical(s,&r,V11_UNOBSERVABLE);
        if(absent||(r.suspect_down&8u)){
            height=pair->local_down_m.value;
            r.height_substituted=1;
            absent=false;
        }
        inhibit=r.suspect_down&7u;
        unsigned trusted=measured&~inhibit;
        /* If backup is unavailable and the original vote collapses, require
         * an unaffected primary plus both witnesses before replacing ONLY
         * down position. Retain the original velocities, attitudes and rates.
         * Keep this dependence explicit and latched until fresh startup. */
        if(!b_ok&&inhibit&&!(trusted&(trusted-1u)))s->conditioned=true;
        if(s->conditioned){
            if(!trusted||s->backup_latched)return reject_vertical(s,&r,V11_UNOBSERVABLE);
            bool anchor=false;
            for(unsigned j=0;j<3;j++)if((trusted&(1u<<j))&&
               fabs(c[j].est.v[2]-s->vertical.last_rate)<.10&&
               fabs(raw[j]-pair->local_down_m.value)<.10)anchor=true;
            if(!anchor)return reject_vertical(s,&r,V11_UNOBSERVABLE);
            r.conditioned_down=measured;
            height=pair->local_down_m.value;
            r.height_substituted=1;
            for(unsigned j=0;j<3;j++){
                if(!(fabs(c[j].est.v[2]-s->vertical.last_rate)<.10))
                    measured&=~(1u<<j);
                c[j].est.p[2]=height;
            }
            inhibit=0;
        }
    }
    /* The locked trial chooses the local pair before launch. It never
     * resolves which datum is correct from a discrepancy alone. The two
     * backup estimators must be explicitly absent in this experiment. */
    if(r.pad_lock){
        height=s->pad.position;
        r.height_substituted=1;
        r.conditioned_down=measured;
        for(unsigned j=0;j<3;j++)if(measured&(1u<<j)){
            c[j].est.p[2]=height;
            c[j].est.v[2]=s->pad.speed;
        }
    }
    if(b_ok && fabs(s->backup[0].p[2]-s->backup[1].p[2])<.10){
        double reference=.5*(s->backup[0].p[2]+s->backup[1].p[2]);
        if(absent||fabs(reference-height)>.25){
            height=reference;
            r.height_substituted=1;
        }
    } else if(absent)return record(s,&r,T10_METROLOGY);
    unsigned good_mask=0,waiting=s->quarantined;
    for(unsigned j=0;j<3;j++){
        unsigned bit=1u<<j;
        if(!(measured&bit)||(inhibit&bit)||!compute_primary(s,in,j,height,&c[j],&r)){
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
#if T10_TRACK_PUBLICATION
    if(r.primary_ok==7u&&pick<3u&&r.agreements!=7u){
        unsigned third=0;
        while(third<3u&&(r.agreements&(1u<<third)))third++;
        if(third<3u){
            unsigned a=(third+1u)%3u,b=(third+2u)%3u;
            bool matches_a=disagreement(&c[a],&c[third])>=0.;
            bool matches_b=disagreement(&c[b],&c[third])>=0.;
            if(!matches_a&&!matches_b){
                /* Checked but incompatible with BOTH members of the only
                 * pair. Require the same 20 matches as for a failed lane. */
                s->quarantined|=1u<<third;
                s->good[third]=0;
                r.primary_ok=r.agreements;
            }else{
                /* Two edges. Only the common vertex agrees with both. */
                pick=matches_a?a:b;
            }
        }
    }
#endif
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

unsigned t10_step(T10Run *s,const T10Input *in)
{
    return evaluate(s,in,false,NULL,NULL,0);
}
unsigned t11_step(T10Run *s,const T10Input *in,const V11Pair *pair)
{
    return evaluate(s,in,true,pair,NULL,0);
}
unsigned t11_pad_step(T10Run *s,const T10Input *in,const V11Pair *pair,
                      const Z11Input *pad,unsigned mode)
{
    if(mode!=Z11_MONITOR&&mode!=Z11_LOCK)mode=3u;
    return evaluate(s,in,true,pair,pad,mode);
}

/* Same closed-loop callback is linked into the static cyclic executive and
 * the host test. A nonzero step, a moment pulse, and one dropped SPI read. */
static T10Run demonstration;
void t10_reset(void){(void)t10_init(&demonstration);}
int t10_tick(unsigned frame)
{
    T10Input u={.frame=frame};
    if(frame>=40u)u.request=C10Target{{.3,-.2,-.4},.04};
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
