/* SPDX-License-Identifier: GPL-3.0-or-later
 * Experiment driver. All inputs and outputs are synthetic, no aircraft I/O. */
#include "mission11.h"
#include "avionics/host/trajectory11.h"
#include <errno.h>
#include <math.h>
#include "src/replay_math11.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum Scenario {
    NOMINAL, PITOT_HIGH, PITOT_SINGLE, FREEZE, STALE, BLOCKED, COMBINED, CREEP, LOAD_ERROR,
    HEIGHT_PAIR, HEIGHT_ALL, TRACKER, GUST, SPI, COMMAND, COMMAND_PAIR, POWER,
    LOSS_PAIR, ZONE_PAIR, MASKED, DARK, JAM, LOSS, SURFACE, FEED, END
};
static const char *const names[]={
    "nominal","pitot-high","pitot-one","freeze","stale","blocked","combined","creep","load-error",
    "height-pair","height-all","tracker","gust","spi","command","command-pair","power",
    "loss-pair","zone-pair","masked-voltage","silent-zone","jam","loss","surface","feed"
};
typedef struct {
    unsigned scenario,index,onset,stride;
    double shear,side_bias;
    M11Input base;
    bool summary,trace,signals,wing;
} Experiment;
typedef struct {
    double peak_height,peak_speed,peak_bank,peak_alpha,peak_pitch,max_tilt,min_cruise_tilt;
    double peak_cross,heading_error;
    unsigned side_rejected;
    double max_kw,final_altitude,last_v,post_motion,post_height;
    double bus[4],bus_peak,bus_kwh,zone_error;
    unsigned disagreement,first_alert,first_fault,shared,dropped,coast,peak_iterations;
} Stats;
static M11Run rig;
static const double deg=180./(2.*F11_HALF_PI);
static int usage(void)
{
    fputs("triplex_tilt CASE [--summary|--states|--signals] [--force-return|--hold-schedule] [--delayed-loss] [--stride frames] [--onset seconds]\n"
          "  --signals requires 22-PID or 24-PID. Use triplex_tilt --profile to check.\n"
          "  PID builds: --managed [--wing-climb metres] [--wing] for handover diagnostics\n"
          "  nominal pitot-high pitot-one freeze stale blocked combined creep load-error\n"
          "  height-pair height-all tracker gust spi command command-pair power\n"
          "  loss-pair jam0..5 loss0..5 surface0..3 feed0..3 zone-pair masked-voltage silent-zone [--alternate-feeds]\n"
          "  [--winding fraction] [--assumed-winding fraction]\n"
          "  [--turn degrees] [--fixed-heading] [--raw-pitot] [--follow-wind|--hold-wind] [--side-bias m/s2]\n"
          "  [--mass kg] [--cg-x m] [--cg-y m] [--rho kg/m3] [--speed m/s]\n"
          "  [--wind-n m/s] [--wind-e m/s] [--wind-d m/s] [--shear m/s] [--lift ratio] [--drag ratio]\n"
          "  [--mass-error kg] [--cg-error m] [--thrust-tau s] [--tilt-tau s] [--substeps 1..16]\n"
          "CSV to stdout. Exit 2: argument, 3: stopped, 4: stream error, 5: audit error.\n",stderr);
    return 2;
}
static bool parse(Experiment *e,int argc,char **argv)
{
    if(argc<2)return false;
    e->scenario=END;
    for(unsigned j=0;j<END;j++){
        if(j<JAM){if(!strcmp(argv[1],names[j]))e->scenario=j;continue;}
        size_t n=strlen(names[j]);
        if(strlen(argv[1])==n+1u&&!strncmp(argv[1],names[j],n)&&
           argv[1][n]>='0'&&argv[1][n]<=(j>=SURFACE?'3':'5')){
            e->scenario=j;e->index=(unsigned)(argv[1][n]-'0');
        }
    }
    if(e->scenario==END)return false;
    F11World *w=&e->base.world;
    f11_defaults(w);
    e->base.cruise_mps=62.;
    double onset=e->scenario==SURFACE?53.:e->scenario==JAM?48.:38.;
    double stride=1.,substeps=2.,turn=0.;
    struct Option{const char *key;double *to,lo,hi;bool integer,seen;};
    struct Option options[]={
#if defined(OT_RATE_PID) && OT_RATE_PID
        {"--wing-climb",&e->base.wing_climb,-6.,8.,false,false},
#endif
        {"--turn",&turn,-30.,30.,false,false},
        {"--side-bias",&e->side_bias,-2.,2.,false,false},
        {"--winding",&w->winding,.20,.70,false,false},
        {"--assumed-winding",&e->base.assumed_winding,.20,.70,false,false},
        {"--shear",&e->shear,-8.,8.,false,false},
        {"--mass",&w->mass,1800.,2800.,false,false},
        {"--speed",&e->base.cruise_mps,40.,75.,false,false},
        {"--rho",&w->rho,.8,1.4,false,false},{"--cg-x",&w->cg[0],-.2,.2,false,false},
        {"--cg-y",&w->cg[1],-.2,.2,false,false},{"--wind-n",&w->wind[0],-15.,15.,false,false},
        {"--wind-e",&w->wind[1],-12.,12.,false,false},{"--wind-d",&w->wind[2],-4.,4.,false,false},
        {"--lift",&w->lift_scale,.3,1.6,false,false},{"--drag",&w->drag_scale,.4,2.,false,false},
        {"--thrust-tau",&w->thrust_tau,.02,.25,false,false},
        {"--tilt-tau",&w->tilt_tau,.08,.9,false,false},
        {"--mass-error",&e->base.mass_error,-250.,250.,false,false},
        {"--cg-error",&e->base.cg_error[0],-.15,.15,false,false},
        {"--stride",&stride,1.,200.,true,false},{"--substeps",&substeps,1.,16.,true,false},
        {"--onset",&onset,0.,137.,false,false}
    };
    for(int i=2;i<argc;i++){
#if defined(OT_RATE_PID) && OT_RATE_PID
        if(!strcmp(argv[i],"--managed")&&!e->base.managed){e->base.managed=true;continue;}
#endif
        if(!e->summary&&!e->trace&&!e->signals&&!e->wing){
#if defined(OT_RATE_PID) && OT_RATE_PID
            if(!strcmp(argv[i],"--wing")){e->wing=true;continue;}
#endif
            if(!strcmp(argv[i],"--summary")){e->summary=true;continue;}
            if(!strcmp(argv[i],"--states")){e->trace=true;continue;}
#if OT_NAV_DIM != 15 && defined(OT_RATE_PID) && OT_RATE_PID
            if(!strcmp(argv[i],"--signals")){e->signals=true;continue;}
#endif
        }
        if(!strcmp(argv[i],"--delayed-loss")&&!e->base.delayed_loss&&e->scenario==LOSS){
            e->base.delayed_loss=true;continue;
        }
        if(!strcmp(argv[i],"--raw-pitot")&&!e->base.raw_pitot){e->base.raw_pitot=true;continue;}
        if(!strcmp(argv[i],"--follow-wind")&&!e->base.follow_wind&&!e->base.hold_wind){
            e->base.follow_wind=true;continue;
        }
        if(!strcmp(argv[i],"--hold-wind")&&!e->base.hold_wind&&!e->base.follow_wind){
            e->base.hold_wind=true;continue;
        }
        if(!strcmp(argv[i],"--fixed-heading")&&!e->base.fixed_heading){e->base.fixed_heading=true;continue;}
        if(!strcmp(argv[i],"--alternate-feeds")&&w->layout==0u){w->layout=1u;continue;}
        if(!strcmp(argv[i],"--hold-schedule")&&e->scenario==JAM&&!e->base.hold_schedule){
            e->base.hold_schedule=true;
            continue;
        }
        if(!strcmp(argv[i],"--force-return")&&e->scenario==LOSS&&!e->base.force_return){
            e->base.force_return=true;
            continue;
        }
        if(i+1>=argc)return false;
        struct Option *opt=NULL;
        for(unsigned j=0;j<sizeof options/sizeof options[0];j++)
            if(!strcmp(argv[i],options[j].key))opt=&options[j];
        if(!opt||opt->seen)return false;
        opt->seen=true;
        char *end=NULL;
        errno=0;
        const char *input=argv[++i];
        double x=strtod(input,&end);
        if(end==input||*end||errno||!isfinite(x)||x<opt->lo||x>opt->hi||
           (opt->integer&&floor(x)!=x))return false;
        *opt->to=x;
    }
    e->base.turn_rad=turn/deg;
    e->base.substeps=(unsigned)substeps;
    if(e->trace&&stride!=1.)return false;
#if defined(OT_RATE_PID) && OT_RATE_PID
    if((e->wing||options[0].seen)&&!e->base.managed)return false;
#endif
    e->stride=(unsigned)stride;
    e->onset=(unsigned)lround(onset*200.);
    return true;
}
static void inject(const Experiment *e,unsigned k,M11Input *u)
{
    *u=e->base;
    u->frame=k;
    if(k<e->onset)return;
    double t=(double)(k-e->onset)*F11_DT;
    /* A real east-wind change starts four seconds after the selected
     * injection time. Both the physical model and measuring chain see it. */
    double h=fmin(1.,fmax(0.,(t-4.)/8.));
    u->world.wind[1]+=e->shear*h*h*(3.-2.*h);
    u->side_load_bias=e->side_bias;
    switch(e->scenario){
    case PITOT_HIGH:case COMBINED:
        for(unsigned i=0;i<3;i++)u->pitot_offset[i]=24.;
        if(e->scenario==COMBINED)u->air_reference_error[0]=-24.;
        break;
    case CREEP:
        for(unsigned i=0;i<3;i++)u->pitot_offset[i]=fmin(18.,1.8*t);
        u->air_reference_error[0]=-u->pitot_offset[0];
        break;
    case PITOT_SINGLE:u->pitot_offset[1]=24.;break;
    case FREEZE:u->frozen_taps=7;break;
    case STALE:for(unsigned i=0;i<3;i++)u->sensor_fault[i]=O10_DP_STALE;break;
    case BLOCKED:u->blocked_refs=6;break;
    case LOAD_ERROR:u->load_bias=-.55;break;
    case HEIGHT_PAIR:case HEIGHT_ALL:
        u->height_offset[0]=u->height_offset[1]=1.;
        if(e->scenario==HEIGHT_ALL)u->height_offset[2]=1.;
        break;
    case TRACKER:u->tracker_bias_m=.3;break;
    case GUST:
        if(t<3.){
            double pulse=rm11_sin(t*(2.*F11_HALF_PI/3.));
            u->world.wind[0]-=3.*pulse*pulse;
            u->world.wind[1]+=2.*pulse*pulse;
            u->world.wind[2]+=1.*pulse*pulse;
            u->world.moment[0]+=600.*pulse;
        }
        break;
    case SPI:if(k==e->onset)u->sensor_fault[1]=O10_IMU_IO;break;
    case COMMAND:case COMMAND_PAIR:
        if(t<.25)u->command_fault=e->scenario==COMMAND?1u:3u;
        break;
    case POWER:u->zone_extra_kw[0]=1100.;break;
    case LOSS_PAIR:u->world.failed=9;break;
    case ZONE_PAIR:u->world.supply_fault=3u;break;
    case MASKED:case DARK:
        u->world.supply_fault=1;
        u->voltage_fault=1;
        if(e->scenario==DARK)u->current_fault=1;
        break;
    case FEED:u->world.supply_fault=1u<<e->index;break;
    case JAM:u->world.jammed=1u<<e->index;break;
    case LOSS:u->world.failed=1u<<e->index;break;
    case SURFACE:u->world.stuck_surface=1u<<e->index;break;
    default:break;
    }
}
static void update(Stats *s,const M11Record *r)
{
    if(r->air_disagree)s->disagreement++;
    if(!s->first_alert&&(r->down_suspect||r->air_disagree||r->phase==M11_ABORT||
       r->votes!=7u||r->status||r->jammed||r->failed||r->stuck_surface||r->supply_lost))s->first_alert=r->frame+1u;
    if(!s->first_fault&&(r->jammed||r->failed||r->stuck_surface||r->supply_lost))s->first_fault=r->frame+1u;
    if(r->status)return;
    if(r->shared_down)s->shared++;
    if(r->votes!=7u)s->dropped++;
    s->peak_height=fmax(s->peak_height,fabs(r->vertical_error));
    s->peak_speed=fmax(s->peak_speed,fabs(r->speed_error));
    s->peak_cross=fmax(s->peak_cross,fabs(r->cross_track));
    s->heading_error=fmax(s->heading_error,fabs(r->yaw-r->action.yaw_ref)*deg);
    s->peak_bank=fmax(s->peak_bank,fabs(r->roll)*deg);
    s->peak_pitch=fmax(s->peak_pitch,fabs(r->pitch)*deg);
    if(r->independent_mps>20.)s->peak_alpha=fmax(s->peak_alpha,fabs(r->alpha)*deg);
    s->max_tilt=fmax(s->max_tilt,r->tilt_max*deg);
    if(r->phase==M11_CRUISE)s->min_cruise_tilt=fmin(s->min_cruise_tilt,r->tilt_min*deg);
    s->max_kw=fmax(s->max_kw,r->max_zone_kw);
    if(r->iterations>s->peak_iterations)s->peak_iterations=r->iterations;
}
/* Separate open-loop consequence, with no new commands. The held-vector
 * hypothesis is not a safety action. Stop if the numerical domain ends. */
static void coast(const Experiment *e,Stats *s)
{
    F11Plant p=rig.plant;
    for(unsigned j=0;j<400u;j++){
        M11Input in;
        inject(e,rig.next+j,&in);
        if(!f11_integrate(&p,&in.world,&rig.last_command,in.substeps))break;
        s->post_motion=fmax(s->post_motion,fabs(p.body.p[2]-rig.plant.body.p[2]));
        s->post_height=-p.body.p[2];
        s->coast++;
    }
}
/* Offline observer only. Integrate a separate delivered-power proxy using
 * the true connection mask and clipped endpoint thrust. No controller may
 * consume these fields. The proxy omits transients and regeneration. */
static bool observe_power(Stats *s,const M11Input *u)
{
    const F11World *w=&u->world;
    const F11Actuators *a=&rig.plant.actual;
    double delivered[6];
    F11Loads loads;
    for(unsigned i=0;i<6;i++)
        delivered[i]=(w->failed&(1u<<i))?0.:fmin(a->thrust[i],f11_cap_at(w->layout,w->supply_fault,i,w->winding));
    if(!f11_loads(&rig.plant,w,&loads)||
       !f11_zone_power(w->layout,w->supply_fault,delivered,a->tilt,
                       sqrt(2.*loads.pressure/w->rho),s->bus))return false;
    for(unsigned j=0;j<4;j++){
        if(!(w->supply_fault&(1u<<j)))s->bus[j]+=u->zone_extra_kw[j];
        s->bus_kwh+=s->bus[j]*F11_DT/3600.;
        s->bus_peak=fmax(s->bus_peak,s->bus[j]);
        s->zone_error=fmax(s->zone_error,fabs(s->bus[j]-rig.last.zone_kw[j]));
    }
    return true;
}
static void header(void)
{
    puts("frame,time_s,phase,north_m,east_m,height_m,height_ref_m,v_n_mps,speed_ref_mps,"
         "v_up_mps,roll_deg,pitch_deg,yaw_deg,alpha_deg,tilt_deg,tilt_ref_deg,support,"
         "pitot_mps,air_ref_mps,zone_kw,energy_kwh,votes,dp_valid,dp_disagree,"
         "air_flags,shared_down,jammed,failed,stuck_surface,limited,iterations,res_t,res_l,res_m,res_n,"
         "t0,t1,t2,t3,t4,t5,a0,a1,a2,a3,a4,a5,la,ra,lv,rv,supply_lost,z0_kw,z1_kw,z2_kw,z3_kw,"
         "bus0_kw,bus1_kw,bus2_kw,bus3_kw,bus_kwh,course_deg,track_mps,cross_m,path_n_m,path_e_m,yaw_ref_deg,withheld_N,withheld_mps,side_error_mps");
}
static bool emit(const M11Record *r,const Stats *s)
{
    const F11Plant *p=&rig.plant;
    double tilt=0.;
    for(unsigned i=0;i<6;i++)tilt+=p->actual.tilt[i]/6.;
    if(printf("%u,%.3f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
              "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.7f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
              r->frame,(double)(r->frame+1u)*F11_DT,m11_phase(r->phase),p->body.p[0],
              p->body.p[1],-p->body.p[2],r->target.altitude,p->body.v[0],r->target.speed,
              -p->body.v[2],r->roll*deg,r->pitch*deg,r->yaw*deg,r->alpha*deg,tilt*deg,
              r->action.tilt_ref*deg,r->measured_support,r->air_mps,r->independent_mps,
              r->max_zone_kw,r->energy_kwh,r->votes,r->pressure_ok,r->air_disagree,
              r->air_flags,r->shared_down,r->jammed,r->failed,r->stuck_surface,r->limited,r->iterations)<0)
        return false;
    for(unsigned j=0;j<4;j++)if(printf(",%.7f",r->action.residual[j])<0)return false;
    for(unsigned j=0;j<6;j++)if(printf(",%.6f",p->actual.thrust[j])<0)return false;
    for(unsigned j=0;j<6;j++)if(printf(",%.6f",deg*p->actual.tilt[j])<0)return false;
    for(unsigned j=0;j<4;j++)if(printf(",%.6f",p->actual.surface[j])<0)return false;
    if(printf(",%u",r->supply_lost)<0)return false;
    for(unsigned j=0;j<4;j++)if(printf(",%.6f",r->zone_kw[j])<0)return false;
    for(unsigned j=0;j<4;j++)if(printf(",%.6f",s->bus[j])<0)return false;
    return printf(",%.9f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.6f,%.9f,%.9f\n",s->bus_kwh,rig.course*deg,
                  r->track_speed,r->cross_track,rig.path_n,rig.path_e,r->action.yaw_ref*deg,
                  r->action.withheld,rig.withheld_mps,rig.horizontal.error)>=0;
}
#if OT_NAV_DIM != 15 && defined(OT_RATE_PID) && OT_RATE_PID
static void signals_header(void)
{
    printf("frame,time_s,phase,votes,lane,failed,supply_lost,limited,blocked,"
           "pitot_mps,air_ref_mps,track_mps,speed_ref_mps,accel_ref_mps2,wing_fraction,"
           "gnss_age_us,gnss_nis,mag_nis,baro_nis,"
           "range_count,terrain_down_m,terrain_sigma_m");
#if OT_NAV_DIM == 24
    printf(",pitot_count,pitot_status,wind_n_mps,wind_e_mps,wind_n_sigma_mps,wind_e_sigma_mps");
#endif
    const char *axes[]={"roll","pitch","yaw"};
    for(unsigned i=0;i<3;i++){
        const char *name=axes[i];
        printf(",%s_target_rad_s,%s_rate_rad_s,%s_p,%s_i,%s_d,%s_ff,%s_request_nm,%s_deficit_nm",
               name,name,name,name,name,name,name,name);
    }
    for(unsigned j=0;j<6;j++)printf(",cmd%u_n,plant%u_n,tilt_cmd%u_rad,tilt_plant%u_rad",j,j,j,j);
    for(unsigned j=0;j<4;j++)printf(",surface_cmd%u_rad,surface_plant%u_rad",j,j);
    putchar('\n');
}

/* Emit only after a committed step. Sensor and controller terms correspond
 * to its input, plant readback to the end of that 5 ms interval. */
static bool signals_row(const M11Record *r)
{
    if(r->selected>=3u)return false;
    const OtRate *rate=&rig.law[r->selected].rate;
    const EkfState *nav=&rig.sensors[r->selected].nav;
    const F11Actuators *a=&r->action.command,*b=&rig.plant.actual;
    if(rate->frame!=r->frame||!rate->primed)return false;
    printf("%u,%.3f,%s,%u,%u,%u,%u,%u,%u,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,"
           "%u,%.12g,%.12g,%.12g,%u,%.12g,%.12g",r->frame,
           (double)(r->frame+1u)*F11_DT,m11_phase(r->phase),r->votes,r->selected,r->failed,
           r->supply_lost,r->limited,rate->blocked,r->air_mps,r->independent_mps,r->track_speed,
           r->target.speed,r->target.acceleration,r->measured_support,(unsigned)nav->gnss_age_us,
           nav->nis[EKF_GNSS],nav->nis[EKF_MAG],nav->nis[EKF_BARO],
           (unsigned)nav->accepted[EKF_RANGE],nav->terrain,sqrt(nav->cov[EKF_TERRAIN][EKF_TERRAIN]));
#if OT_NAV_DIM == 24
    printf(",%u,%u,%.12g,%.12g,%.12g,%.12g",(unsigned)nav->accepted[EKF_PITOT],
           nav->reason[EKF_PITOT],nav->wind[0],nav->wind[1],
           sqrt(nav->cov[EKF_WIND][EKF_WIND]),sqrt(nav->cov[EKF_WIND+1][EKF_WIND+1]));
#endif
    for(unsigned i=0;i<3;i++)
        printf(",%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g",rate->target[i],
               rate->omega[i],rate->p[i],rate->prior_i[i],rate->d[i],rate->ff[i],
               r->action.demand[i+1],r->action.residual[i+1]);
    for(unsigned i=0;i<6;i++)
        printf(",%.12g,%.12g,%.12g,%.12g",a->thrust[i],b->thrust[i],a->tilt[i],b->tilt[i]);
    for(unsigned i=0;i<4;i++)printf(",%.12g,%.12g",a->surface[i],b->surface[i]);
    return putchar('\n')!=EOF&&!ferror(stdout);
}
#endif
#if defined(OT_RATE_PID) && OT_RATE_PID
static bool wing_row(const M11Record *r)
{
    const OtWingCommand *w=&r->action.wing;
    return printf("%u,%s,%s,%u,%u,%u,%u,%u,%u,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,"
                  "%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f\n",
        r->frame,m11_phase(r->phase),ot_wing_mode(w->mode),r->selected,r->votes,
        r->wing_votes,r->return_votes,w->flags,r->action.slew_mask,w->blend,
        w->lateral_blend,w->heading_blend,w->lateral_limit,w->reserve,
        r->measured_support,r->tilt_min,r->action.tilt_ref,w->tilt_ceiling,
        w->min_tas,w->tas,w->tas_sp,r->target.altitude,r->vertical_error,w->climb_demand,
        w->energy,w->balance,w->power_sp,w->power_measured,w->thrust_accel,w->vertical_accel,
        w->track.error,w->track.crab,w->rate_ff,r->action.roll_ref,r->action.pitch_ref)>=0;
}
#endif
int main(int argc,char **argv)
{
    if(argc==2&&!strcmp(argv[1],"--profile")){
#if defined(OT_RATE_PID) && OT_RATE_PID
        printf("%d-PID\n",OT_NAV_DIM);
#else
        printf("%d-P\n",OT_NAV_DIM);
#endif
        return 0;
    }
    Experiment e={};
    if(!parse(&e,argc,argv))return usage();
    if(!m11_init(&rig,&e.base.world))return 3;
    Stats s={.min_cruise_tilt=100.};
    if(e.trace&&!trajectory11_open())return 4;
    if(!e.summary&&!e.trace&&!e.signals&&!e.wing)header();
#if defined(OT_RATE_PID) && OT_RATE_PID
    if(e.wing)puts("frame,phase,mode,lane,votes,wing_votes,return_votes,flags,slew_mask,blend,"
        "lateral_blend,heading_blend,lateral_limit_mps2,"
        "lift_capacity_ratio,support,tilt_min_rad,tilt_req_rad,tilt_ceiling_rad,min_tas_mps,tas_mps,"
        "tas_sp_mps,height_sp_m,height_error_m,climb_sp_mps,total_Jkg,balance_Jkg,power_sp_Wkg,"
        "power_Wkg,thrust_accel_mps2,vertical_accel_mps2,cross_m,crab_rad,yaw_ff_radps,roll_sp_rad,pitch_sp_rad");
#endif
#if OT_NAV_DIM != 15 && defined(OT_RATE_PID) && OT_RATE_PID
    if(e.signals)signals_header();
#endif
    for(unsigned k=0;k<M11_FRAMES;k++){
        M11Input u;
        inject(&e,k,&u);
        unsigned result=m11_step(&rig,&u);
        update(&s,&rig.last);
        if(rig.horizontal.invalid&&!s.side_rejected)s.side_rejected=k+1u;
        if(result){coast(&e,&s);break;}
        if(!observe_power(&s,&u))return 5;
        if(e.trace){
            if(!trajectory11_write(&rig))return 4;
        }else if(!e.summary&&(k%e.stride==0||k+1u==M11_FRAMES)){
#if defined(OT_RATE_PID) && OT_RATE_PID
            if(e.wing){
                if(!wing_row(&rig.last))return 4;
                continue;
            }
#endif
#if OT_NAV_DIM != 15 && defined(OT_RATE_PID) && OT_RATE_PID
            if(e.signals){
                if(!signals_row(&rig.last))return 4;
                continue;
            }
#endif
            if(!emit(&rig.last,&s))return 4;
        }
    }
    if(fflush(stdout))return 4;
    s.final_altitude=-rig.plant.body.p[2];
    s.last_v=rig.plant.body.v[0]*rm11_cos(rig.course)+rig.plant.body.v[1]*rm11_sin(rig.course);
    bool latent=(e.scenario==JAM||e.scenario==SURFACE||e.scenario==LOSS||e.scenario==FEED||e.scenario==MASKED||e.scenario==DARK)&&!s.first_fault;
    const char *outcome=rig.terminal?"STOP":latent?"LATENT":rig.aborted?"ABORT":
        rig.diverted?"FORWARD":rig.fixed?"FIXED":rig.holding?"RETAIN":
        (s.peak_height>.75||s.peak_speed>2.||s.min_cruise_tilt<85.||s.peak_cross>5.||
         fabs(s.final_altitude-2.)>.25||fabs(s.last_v)>.25)?"MISS":"TRACK";
    fprintf(stderr,"TILT case=%s outcome=%s frames=%u code=%s detail=%u alert=%d abort=%d "
            "fault=%d supply=%u shortfall=%u hover_need=%.5f air_flags=%u rejected=%u shared=%u mismatch=%u limited=%u max_iter=%u "
            "max_h_error=%.7f max_v_error=%.7f bank=%.5f pitch=%.5f alpha=%.5f "
            "max_tilt=%.5f cruise_min=%.5f max_kw=%.5f kwh=%.6f final_h=%.7f final_v=%.7f "
            "north=%.5f coast=%u coast_dh=%.6f coast_h=%.6f "
            "bus_peak=%.5f bus_kwh=%.6f zone_error=%.6f "
            "east=%.6f max_cross=%.6f yaw_error=%.6f course=%.6f side_rejected=%d hold_h=%.6f governed=%u withheld_mps=%.7f\n",
            argv[1],outcome,rig.next,m11_code(rig.terminal),rig.last.detail,(int)s.first_alert-1,
            rig.aborted?(int)rig.abort_frame:-1,(int)s.first_fault-1,rig.last.supply_lost,rig.last.shortfall,
            rig.last.hover_need>0.?rig.last.hover_need:rig.hover_need,rig.air_flags,s.dropped,s.shared,
            s.disagreement,rig.limited_ticks,s.peak_iterations,s.peak_height,s.peak_speed,
            s.peak_bank,s.peak_pitch,s.peak_alpha,s.max_tilt,
            s.min_cruise_tilt>90.001?-1.:s.min_cruise_tilt,s.max_kw,rig.energy_kwh,
            s.final_altitude,s.last_v,rig.plant.body.p[0],s.coast,s.post_motion,s.post_height,s.bus_peak,s.bus_kwh,s.zone_error,
            rig.plant.body.p[1],s.peak_cross,s.heading_error,rig.course*deg,(int)s.side_rejected-1,rig.holding?rig.divert_height:-1.,rig.governed,rig.withheld_mps);
#if defined(OT_RATE_PID) && OT_RATE_PID
    if(rig.managed)fprintf(stderr,"WING accepted_frames=%u requested_return=%u last_mode=%s\n",
                           rig.wing_frames,(unsigned)rig.return_requested,ot_wing_mode(rig.last.action.wing.mode));
#endif
    return rig.terminal?3:0;
}
