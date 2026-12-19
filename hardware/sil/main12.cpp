/* SPDX-License-Identifier: GPL-3.0-or-later
 * Print a host-only mission timeline or a canonical state stream.
 * No device access, wall-time pacing, external command or output interfaces. */
#include "cases12.h"
#include "trajectory11.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    S12Case selected;
    unsigned frames, stride;
    bool summary, states, details;
} Options;
typedef struct {
    unsigned accepted, dropped, rejected, conflicts, stale, echo, fast, witness, repeats;
    unsigned bad_frames, reduced, aborted, late, bad_crc, replays, expired;
    double height_error, tilt;
} Totals;
static B12Run rig;

static int usage(void)
{
    fputs("triplex_bench --list\n"
          "triplex_bench CASE [--frames N] [--at FRAME] [--span N] [--lanes 1..7] [--node 0..9]\n"
          "  [--summary | --states | [--details] [--stride N]]\n"
          "Frame numbers start at zero. The default run ends at 27600 or first refusal.\n"
          "Exit 2 invalid arguments, 3 simulation stopped, 4 stream error. Offline only.\n",stderr);
    return 2;
}

static bool number(const char *p,unsigned *x,unsigned low,unsigned high)
{
    if(!p||!*p||(*p=='0'&&p[1]))return false;
    unsigned a=0;
    for(;*p;p++){
        if(*p<'0'||*p>'9')return false;
        a=10u*a+(unsigned)(*p-'0');
        if(a>high)return false;
    }
    if(a<low)return false;
    *x=a;
    return true;
}
static bool parse(Options *o,int argc,char **argv)
{
    S12Case *s=&o->selected;
    if(argc<2||!s12_lookup(argv[1],s))return false;
    o->frames=M11_FRAMES;
    o->stride=1;
    struct Opt {const char *flag;unsigned *value,min,max;bool set;};
    struct Opt keys[]={
        {"--frames",&o->frames,1,M11_FRAMES,false},{"--at",&s->onset,0,M11_FRAMES-1,false},
        {"--span",&s->span,1,M11_FRAMES,false},{"--lanes",&s->lanes,1,7,false},
        {"--node",&s->node,0,9,false},{"--stride",&o->stride,1,M11_FRAMES,false}
    };
    for(int i=2;i<argc;i++){
        if(!strcmp(argv[i],"--details")&&!o->details){o->details=true;continue;}
        if(!strcmp(argv[i],"--summary")&&!o->summary){o->summary=true;continue;}
        if(!strcmp(argv[i],"--states")&&!o->states){o->states=true;continue;}
        struct Opt *key=NULL;
        for(unsigned j=0;j<sizeof keys/sizeof keys[0];j++)if(!strcmp(keys[j].flag,argv[i]))key=keys+j;
        if(!key||key->set||i+1>=argc||!number(argv[++i],key->value,key->min,key->max))return false;
        key->set=true;
    }
    if((o->summary&&o->states)||((o->summary||o->states)&&(keys[5].set||o->details)))return false;
    if(!strcmp(s->name,"nominal")&&(keys[1].set||keys[2].set||keys[3].set))return false;
    if(keys[4].set&&strcmp(s->name,"split")&&strcmp(s->name,"gap")&&strcmp(s->name,"node-clock"))return false;
    if(keys[3].set&&(!strcmp(s->name,"node-clock")||!strcmp(s->name,"late-link")||
       !strcmp(s->name,"reverse")||!strcmp(s->name,"loss0")))return false;
    return s->onset<o->frames;
}

static unsigned list_cases(void)
{
    puts("case,onset,span,lanes,node");
    for(unsigned i=0;i<s12_count();i++){
        S12Case s;
        if(!s12_lookup(s12_name(i),&s))return 2;
        printf("%s,%u,%u,%u,%u\n",s.name,s.onset,s.span,s.lanes,s.node);
    }
    return 0;
}

static unsigned reject_count(const B12Report *r)
{
    unsigned n=0;
    for(unsigned j=1;j<N12_STATUSES;j++)n+=r->rejected[j];
    return n;
}
static void add(Totals *t)
{
    const B12Report *r=&rig.report;
    t->accepted+=r->accepted;
    t->dropped+=r->lost;
    unsigned n=reject_count(r);
    t->rejected+=n;
    if(n||r->lost)t->bad_frames++;
    t->conflicts|=r->conflict_mask;
    t->stale|=r->stale_grant;
    t->echo|=r->echo_fault;
    t->fast|=r->fast_fault;
    t->witness|=r->window_fault;
    t->repeats|=r->repeated_grant;
    t->bad_crc+=r->rejected[N12_CRC];
    t->replays+=r->rejected[N12_FRAME];
    t->expired+=r->rejected[N12_EPOCH];
    t->late+=r->rejected[N12_TIME];
    if(r->committed){
        const M11Run *run=&rig.flight;
        if(run->last.votes!=7)t->reduced++;
        if(run->aborted)t->aborted++;
        t->height_error=fmax(t->height_error,fabs(run->last.vertical_error));
        t->tilt=fmax(t->tilt,run->last.tilt_max);
    }
}
static void trace_header(bool details)
{
    printf("frame,time_s,commit,stage,flight,phase,offer_mask,permit_a,permit_b,path_a,path_b,"
         "vote_mask,selected,ready_ends,no_pair_ends,split_ends,accepted,lost,rejected,crc,"
         "old_frame,epoch,time,conflict_mask,fast_fault,window_fault,stale_grant,replayed_grant,"
         "echo_fault,uncommanded,offline,pressure_ok,air_flags,height_m,speed_mps,tilt_deg,energy_kwh,"
         "end0,end1,end2,end3,end4,end5,end6,end7,end8,end9");
    if(details)printf(",nav_mask,imu_ok,baro_ok,mag_ok,gnss_ok,dp_ok,imu_io,baro_io,mag_io,gnss_io,dp_io,"
                      "baro_age_us,mag_age_us,gnss_age_us,nav_height_m,nav_roll_deg,nav_pitch_deg,nav_yaw_deg,"
                      "force_N,roll_Nm,pitch_Nm,yaw_Nm");
    putchar('\n');
}
static void detail_fields(const M11Run *m,const B12Report *r)
{
    /* The current state cannot supply observations for a rejected frame.
     * Leave its fields empty, including the case of an early sensor stop. */
    if(!r->committed){
        for(unsigned i=0;i<22u;i++)putchar(',');
        return;
    }
    const unsigned order[]={O10_IMU,O10_BARO,O10_MAG,O10_GNSS,O10_DP};
    unsigned available=0,ok[5]={},io[5]={};
    for(unsigned i=0;i<3;i++){
        const O10State *a=m->sensors+i;
        if(a->next!=r->frame+1u)continue;
        if(a->available)available|=1u<<i;
        for(unsigned j=0;j<5;j++){
            if(a->status[order[j]]==S_OK)ok[j]|=1u<<i;
            if(a->status[order[j]]==S_IO)io[j]|=1u<<i;
        }
    }
    printf(",%u",available);
    for(unsigned j=0;j<5;j++)printf(",%u",ok[j]);
    for(unsigned j=0;j<5;j++)printf(",%u",io[j]);
    const O10State *a=m->sensors+m->last.selected;
    for(unsigned j=0;j<3;j++)printf(",%u",a->age_us[j]);
    /* FRD -> NED, before optional height witness substitution. */
    const O10NavReal *q=a->nav.q;
    double w=q[0],x=q[1],y=q[2],z=q[3],scale=90./F11_HALF_PI;
    double norm=w*w+x*x+y*y+z*z;
    double roll=atan2(2.*(w*x+y*z),norm-2.*(x*x+y*y));
    double pitch=asin(fmax(-1.,fmin(1.,2.*(w*y-z*x)/norm)));
    double yaw=atan2(2.*(w*z+x*y),norm-2.*(y*y+z*z));
    printf(",%.5f,%.5f,%.5f,%.5f",-(double)a->nav.p[2],roll*scale,pitch*scale,yaw*scale);
    for(unsigned j=0;j<4;j++)printf(",%.4f",m->last.action.demand[j]);
}
static void trace(bool details)
{
    const B12Report *r=&rig.report;
    const M11Run *m=&rig.flight;
    const F11Plant *p=&m->plant;
    double angle=0;
    for(unsigned i=0;i<6;i++)angle+=p->actual.tilt[i];
    printf("%u,%.3f,%u,%s,%s,%s",r->frame,(double)m->next*F11_DT,r->committed?1u:0u,
           b12_reason(r->cause),m11_code(r->control),m11_phase(r->phase));
    const unsigned masks[]={
        r->proposals,r->permits[0],r->permits[1],r->valid_path[0],r->valid_path[1],
        r->committed?m->last.votes:0u,r->committed?m->last.selected:static_cast<unsigned>(M11_NONE),
        r->destinations,r->no_pair,r->disagreement,r->accepted,r->lost,reject_count(r),
        r->rejected[N12_CRC],r->rejected[N12_FRAME],r->rejected[N12_EPOCH],r->rejected[N12_TIME],
        r->conflict_mask,r->fast_fault,r->window_fault,r->stale_grant,r->repeated_grant,
        r->echo_fault,r->uncommanded,rig.fabric.off,m->last.pressure_ok,m->last.air_flags
    };
    for(unsigned j=0;j<sizeof masks/sizeof masks[0];j++)printf(",%u",masks[j]);
    printf(",%.7f,%.7f,%.7f,%.8f",-p->body.p[2],p->body.v[0],angle*15./F11_HALF_PI,m->energy_kwh);
    for(unsigned j=0;j<N12_ENDS;j++)printf(",%u",r->voted[j]);
    if(details)detail_fields(m,r);
    putchar('\n');
}
static void summary(const Options *opts,const Totals *t)
{
    const B12Report *r=&rig.report;
    const S12Case *s=&opts->selected;
    puts("case,onset,span,lanes,node,requested,committed,last_attempt,stage,flight,phase,"
         "accepted,lost,rejected,crc,old_frame,old_epoch,bad_time,conflict_mask,fast_fault,window_fault,"
         "stale_grant,replayed_grant,echo_fault,affected_frames,reduced_frames,abort_frames,no_pair_ends,"
         "split_ends,final_height_m,peak_error_m,peak_tilt_deg,energy_kwh");
    printf("%s,%u,%u,%u,%u,%u,%u,%u,%s,%s,%s",s->name,s->onset,s->span,s->lanes,s->node,
           opts->frames,rig.fabric.commits,r->frame,b12_reason(r->cause),m11_code(r->control),m11_phase(r->phase));
    const unsigned numbers[]={t->accepted,t->dropped,t->rejected,t->bad_crc,t->replays,t->expired,t->late,
        t->conflicts,t->fast,t->witness,t->stale,t->repeats,t->echo,t->bad_frames,t->reduced,t->aborted,
        r->no_pair,r->disagreement};
    for(unsigned i=0;i<sizeof numbers/sizeof numbers[0];i++)printf(",%u",numbers[i]);
    printf(",%.7f,%.7f,%.7f,%.8f\n",-rig.flight.plant.body.p[2],t->height_error,
           t->tilt*90./F11_HALF_PI,rig.flight.energy_kwh);
}
int main(int argc,char **argv)
{
    if(argc==2&&!strcmp(argv[1],"--list")){
        unsigned status=list_cases();
        return fflush(stdout)||ferror(stdout)?4:(int)status;
    }
    Options opts={};
    if(!parse(&opts,argc,argv))return usage();
    F11World world;
    f11_defaults(&world);
    if(!b12_init(&rig,&world,91))return 2;
    Totals totals={};
    if(opts.states&&!trajectory11_open())return 4;
    if(!opts.summary&&!opts.states)trace_header(opts.details);
    unsigned prior_phase=M11_RETAIN+1u;
    for(unsigned k=0;k<opts.frames;k++){
        M11Input u;
        B12Faults f;
        if(!s12_stimulus(&opts.selected,k,&u,&f))return 2;
        unsigned status=b12_step(&rig,&u,&f);
        add(&totals);
        if(opts.states){
            if(rig.report.committed&&!trajectory11_write(&rig.flight))return 4;
        }else if(!opts.summary){
            unsigned event=opts.selected.onset,end=event+opts.selected.span;
            /* Keep a short startup history, a delayed barometer read,
             * and the re-entry boundary visible even with a long stride. */
            bool boundary=opts.details&&(prior_phase!=rig.report.phase||
                (k<200u&&k%20u==0u)||k==3u||k==event+19u||k==event+20u||
                (k+1u>=event&&k<=event+4u)||(k+1u>=end&&k<=end+1u)||
                k==end+19u||k==end+20u);
            if(k%opts.stride==0u||status||k==event||k==end||k+1u==opts.frames||boundary)
                trace(opts.details);
            prior_phase=rig.report.phase;
        }
        if(status)break;
    }
    if(opts.summary)summary(&opts,&totals);
    if(fflush(stdout)||ferror(stdout))return 4;
    return rig.terminal?3:0;
}
