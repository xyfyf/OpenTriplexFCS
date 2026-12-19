/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic inputs are introduced in acquire(). The three controllers see
 * estimates, estimated environment, measured loads and actuator readback. */
#include "mission11.h"
#include "tilt_internal.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "flight_profile11.h"
#endif
#include <string.h>

#include "mission_internal.h"

static unsigned count(unsigned mask)
{
    unsigned n=0;
    while(mask){mask&=mask-1u;n++;}
    return n;
}
bool m11_init(M11Run *s,const F11World *w)
{
    if(!s)return false;
    memset(s,0,sizeof *s);
    if(!f11_reset(&s->plant,w))return false;
    s->layout=w->layout;
    s->last_command=s->previous=s->plant.actual;
    for(unsigned i=0;i<3;i++)o10_reset(&s->sensors[i],i);
    v11_reset(&s->vertical);
    g10_reset(&s->guard);
    s->initialized=true;
    return true;
}
static bool stimulus(const M11Input *in)
{
    if(!in||!in->substeps||in->substeps>16||in->command_fault>7||in->frozen_taps>7||
       in->blocked_refs>7||in->witness_outage>3||in->voltage_fault>15||in->current_fault>15||!valid(in->load_bias,-1.,1.)||!valid(in->mass_error,-300.,300.)||
       !valid(in->side_load_bias,-2.,2.)||!valid(in->density_error,-.3,.3)||!valid(in->tracker_bias_m,-10.,10.)||
       !valid(in->doppler_bias_mps,-2.,2.)||!valid(in->turn_rad,-.53,.53))return false;
    if(in->assumed_winding!=0.&&!valid(in->assumed_winding,.20,.70))return false;
    for(unsigned i=0;i<3;i++){
        if(in->sensor_fault[i]>=O12_FAULT_COUNT||!valid(in->pitot_offset[i],-100.,100.)||
           !valid(in->height_offset[i],-10.,10.)||!valid(in->air_reference_error[i],-30.,30.)||
           !valid(in->cg_error[i],-.3,.3))return false;
    }
    for(unsigned j=0;j<4;j++)if(!valid(in->zone_extra_kw[j],0.,2000.))return false;
    return true;
}
/* Current pickoffs are synthetic, quantized and sampled at 50 Hz. The
 * source can fail independently of the four bus voltage indications. */
static void current_samples(const M11Input *in,const F11Actuators *x,double amps[6][2])
{
    for(unsigned station=0;station<6;station++){
        unsigned mask=in->world.supply_fault^in->current_fault;
        double fraction=f11_cap(in->world.layout,mask,station)/7000.;
        double ratio=x->thrust[station]/4000.;
        double total=250.*ratio*sqrt(ratio);
        for(unsigned j=0;j<2;j++){
            unsigned zone=f11_feed_id(in->world.layout,station,j);
            amps[station][j]=(mask&(1u<<zone))?0.:round(10.*total/(2.*fraction))*.1;
        }
    }
}
static void current_check(M11Run *s,double amps[6][2])
{
    unsigned absent[4]={};
    for(unsigned station=0;station<6;station++){
        if(s->last_command.thrust[station]<600.)continue;
        for(unsigned j=0;j<2;j++){
            unsigned zone=f11_feed_id(s->layout,station,j);
            if(amps[station][j]<.5&&amps[station][1u-j]>3.)absent[zone]++;
        }
    }
    for(unsigned z=0;z<4;z++){
        if(absent[z]<2u)s->missing_current[z]=0;
        else if(s->missing_current[z]<3u)s->missing_current[z]++;
        if(s->missing_current[z]>=3u)s->supply_lost|=1u<<z;
    }
}
static unsigned acquire(M11Run *s,const M11Input *in,const F11Loads *loads,M11Candidates *c,M11Record *r,
                        unsigned offline)
{
    const F11World *w=&in->world;
    const O10Truth *x=&s->plant.body;
    if(w->layout!=s->layout)return M11_INPUT;
    /* Discrete low-voltage readback from synthetic buses. Sensor faults
     * are independently injectable. No flight response time is implied. */
    for(unsigned z=0;z<4;z++){
        unsigned bit=1u<<z;
        double voltage=((w->supply_fault^in->voltage_fault)&bit)?0.:800.;
        if(voltage<500.)s->supply_lost|=bit;
    }
    if(in->frame%4u==0u){
        double amps[6][2];
        current_samples(in,&s->plant.actual,amps);
        current_check(s,amps);
    }
    r->supply_lost=s->supply_lost;
    if(count(s->supply_lost)>1u)return M11_NO_EXIT;
    unsigned k=in->frame;
    V11Pair pair=v11_instruments(k,x->p[2]+in->tracker_bias_m,x->v[2]+in->doppler_bias_mps);
    if(in->witness_outage&1u)pair.local_down_m.valid=false;
    if(in->witness_outage&2u)pair.doppler_down_mps.valid=false;
    r->detail=v11_observe(&s->vertical,k,&pair);
    if(r->detail)return M11_VERTICAL;
    double down[4]={},speed[3]={};
    double forward=sqrt(2.*loads->pressure/w->rho);
    double wind[3];
    for(unsigned j=0;j<3;j++){
        wind[j]=round(w->wind[j]*10.)*.1+in->air_reference_error[j];
        if(k&&(!(s->air_flags&M11_SUPPORT)||in->follow_wind)&&fabs(wind[j]-s->wind[j])>.5)
            s->air_flags|=M11_WIND_STEP;
        if(!k&&fabs(wind[j])>18.)return M11_AIRDATA;
    }
    /* When the independent support estimate contradicts both air paths,
     * continuing to follow the same drifting wind input can amplify error
     * near hover. Compare against a delayed hold with bounded slew. This
     * value is no substitute for an independent, current air observation. */
    if((s->air_flags&M11_SUPPORT)&&!in->follow_wind){
        for(unsigned j=0;j<3;j++){
            double desired=s->wind_hold[j]+(j<2?s->wind_adjust[j]:0.);
            s->wind[j]+=bound(desired-s->wind[j],-2.*F11_DT,2.*F11_DT);
        }
    }else if(!(s->air_flags&M11_WIND_STEP)){
        memcpy(s->wind,wind,sizeof wind);
        if(!k)for(unsigned i=0;i<20;i++)memcpy(s->wind_history[i],wind,sizeof wind);
        if(k%40u==0){
            memcpy(s->wind_hold,s->wind_history[s->wind_slot],sizeof wind);
            memcpy(s->wind_history[s->wind_slot],wind,sizeof wind);
            s->wind_slot=(s->wind_slot+1u)%20u;
        }
    }
    for(unsigned i=0;i<3;i++){
        unsigned bit=1u<<i;
        F11Sense *m=&c->sense[i];
        C10Estimate *e=&m->nav;
        O10State *a=&s->sensors[i];
        if(offline&bit){
            /* A powered-down processor cannot update its filter, provide
             * a fresh accelerometer or participate in a later vote. The
             * bus model latches a full lane power loss for this mission. */
            a->available=false;
            s->pressure_valid&=~bit;
            continue;
        }
        m->layout=s->layout;
        m->winding=s->assumed_winding;
        m->fixed_heading=in->fixed_heading;
        m->supply_lost=s->supply_lost;
        m->mass=w->mass+in->mass_error;
        m->density=w->rho+in->density_error;
        if(!valid(m->density,.7,1.5)||!valid(m->mass,1600.,3000.))return M11_INPUT;
#if OT_NAV_DIM == 24
        a->air_density=m->density;
#endif
        double indicated=fmax(0.,forward+in->pitot_offset[i]);
        if(!(in->frozen_taps&bit))s->held_pressure[i]=.5*w->rho*indicated*indicated;
        /* Recenter only the forward coordinate of the synthetic GNSS scene,
         * at a GNSS boundary without pending delayed barometer replay.
         * Leave covariance and the global inertial trajectory continuous. */
        if(k%20u==0u&&!a->bmp.busy&&a->nav.p[0]>3000.f){
            s->local_n[i]+=2000.;
            a->nav.p[0]-=2000.f;
        }
        O10Truth local=*x;
        local.p[0]-=s->local_n[i];
        bool ok=o11_step_air(a,k,&local,in->sensor_fault[i],s->held_pressure[i],
                             e->p,e->v,e->q,e->omega);
        if(k%4u==0u){
            if(a->status[O10_DP]==S_OK){
                s->pressure[i]=a->differential.pa;
                s->pressure_valid|=bit;
            }else s->pressure_valid&=~bit;
        }
        if(!ok)continue;
        e->p[0]+=s->local_n[i];
        e->p[2]+=in->height_offset[i];
        down[i]=e->p[2];
        speed[i]=e->v[2];
        c->measured|=bit;
        /* Local wind estimate is a separate synthetic measurement. Its
         * shared reference and common errors are explicit study variables. */
        double ground[3],air[3];
        for(unsigned j=0;j<3;j++){
            m->wind[j]=s->wind[j];
            m->cg[j]=w->cg[j]+in->cg_error[j];
            ground[j]=e->v[j]-m->wind[j];
        }
        rotate11(e->q,ground,true,air);
        c->reference[i]=fmax(0.,air[0]);
        c->pitot[i]=sqrt(2.*fmax(0.,s->pressure[i])/m->density);
        m->feedback=s->plant.actual;
        for(unsigned j=0;j<6;j++){
            m->feedback.thrust[j]=round(m->feedback.thrust[j]*2.)*.5;
            m->feedback.tilt[j]=bound(round(m->feedback.tilt[j]*20000.)/20000.,0.,F11_HALF_PI);
        }
        if((s->pressure_valid&bit)&&a->now-a->differential.us<=15000u){
            r->pressure_ok|=bit;
            if(fabs(c->pitot[i]-c->reference[i])>2.5+.035*c->reference[i])
                r->air_disagree|=bit;
        }
    }
    if(count(c->measured)<2u)return M11_SENSORS;
    r->detail=v11_compare(&s->vertical,down,speed,c->measured);
    if(r->detail)return M11_VERTICAL;
    double accel[3]={};
    unsigned imu=0;
    for(unsigned i=0;i<3;i++)if(o11_down_accel(s->sensors+i,accel+i))imu|=1u<<i;
    r->detail=v11_motion(&s->vertical,accel,imu);
    if(r->detail)return M11_VERTICAL;
    r->down_suspect=s->vertical.latched;
    if(r->down_suspect){
        unsigned anchors=c->measured&~r->down_suspect;
        if(!anchors){r->detail=V11_UNOBSERVABLE;return M11_VERTICAL;}
        if(count(anchors)<2u){
            r->shared_down=c->measured;
            for(unsigned i=0;i<3;i++){
                if(fabs(speed[i]-s->vertical.last_rate)>.10)c->measured&=~(1u<<i);
                c->sense[i].nav.p[2]=pair.local_down_m.value;
            }
        }else c->measured=anchors;
    }
    return M11_OK;
}
/* Derive the non-propulsive vertical load from calibrated specific force
 * minus measured rotor forces. Do not ask the aerodynamic model for lift. */
static double support(const O10State *a,const F11Sense *m)
{
    double f[3],ned[3];
    for(unsigned j=0;j<3;j++)f[j]=a->imu.a[j]-a->nav.ba[j];
    for(unsigned j=0;j<6;j++){
        double t=m->feedback.thrust[j]/m->mass,b=m->feedback.tilt[j];
        f[0]-=t*rm11_sin(b);
        f[2]+=t*rm11_cos(b);
    }
    rotate11(m->nav.q,f,false,ned);
    return -ned[2]/F11_G;
}
/* In this model the rotors have no body-y force. Use the measured side
 * specific force and a local small-slip derivative as a bounded innovation.
 * The three chains share the model. Disable the update at low axial speed
 * where this inversion is ill-conditioned. No axial wind is observed here. */
static void side_load(M11Run *s,const M11Input *in,const M11Candidates *c,unsigned checked)
{
    /* Each monitored path is compared with an integrated velocity change.
     * Both still share the navigation solution, timing and IMU model. */
    double velocity[2]={},accel[2]={};
    double weight=1./(double)count(checked);
    for(unsigned i=0;i<3;i++)if(checked&(1u<<i)){
        const C10Estimate *nav=&c->sense[i].nav;
        const O10State *a=s->sensors+i;
        double body[3],ned[3];
        for(unsigned j=0;j<3;j++)body[j]=a->imu.a[j]-a->nav.ba[j];
        body[1]+=in->side_load_bias;
        rotate11(nav->q,body,false,ned);
        for(unsigned j=0;j<2;j++){
            velocity[j]+=weight*nav->v[j];
            accel[j]+=weight*ned[j];
        }
    }
    bool usable_force=d11_consistent(&s->horizontal,in->frame,velocity,accel);
    if(!(s->air_flags&M11_SUPPORT)||in->follow_wind||in->hold_wind)return;
    if(!usable_force){
        s->air_flags|=M11_SIDE;
        s->wind_adjust[0]=s->wind_adjust[1]=0.;
        return;
    }
    double residual[2]={};
    unsigned usable=0;
    for(unsigned i=0;i<3;i++)if(checked&(1u<<i)){
        const F11Sense *m=c->sense+i;
        const O10State *a=s->sensors+i;
        double relative[3],air[3],rpy[3];
        for(unsigned j=0;j<3;j++)relative[j]=m->nav.v[j]-m->wind[j];
        rotate11(m->nav.q,relative,true,air);
        if(air[0]<13.)continue;
        double side=a->imu.a[1]-a->nav.ba[1]+in->side_load_bias;
        double measured=-side*m->mass/(4.15*m->density*air[0]);
        if(!valid(measured,-20.,20.))continue;
        double innovation=bound(air[1]-measured,-4.,4.)*smooth(air[0],13.,22.);
        euler11(m->nav.q,rpy);
        residual[0]-=rm11_sin(rpy[2])*innovation;
        residual[1]+=rm11_cos(rpy[2])*innovation;
        usable++;
    }
    if(usable>=2u)for(unsigned j=0;j<2;j++){
        double rate=bound(3.*residual[j]/(double)usable,-2.,2.);
        s->wind_adjust[j]=bound(s->wind_adjust[j]+F11_DT*rate,-12.,12.);
    }
}
static unsigned monitor_air(M11Run *s,const M11Input *in,M11Candidates *c,M11Record *r)
{
    unsigned checked=c->measured&~in->blocked_refs;
    if(count(checked)<2u)return M11_AIRDATA;
    unsigned air_ok=checked&r->pressure_ok&~r->air_disagree;
    double lift=0.,speed=0.,expected=0.;
    for(unsigned i=0;i<3;i++)if(checked&(1u<<i)){
        const F11Sense *m=c->sense+i;
        double rel[3],air[3];
        for(unsigned j=0;j<3;j++)rel[j]=m->nav.v[j]-m->wind[j];
        rotate11(m->nav.q,rel,true,air);
        double alpha=rm11_atan2(air[2],fmax(1.,air[0]));
        double cl=bound(.22+4.*alpha,-.9,1.2);
        expected+=7.*m->density*c->reference[i]*c->reference[i]*cl/(m->mass*F11_G);
        lift+=support(&s->sensors[i],m);
        speed+=along11(c->sense[i].nav.v,s->course);
    }
    double inv=1./(double)count(checked);
    double sensed=lift*inv+in->load_bias;
    if(fabs(sensed-s->measured_support)>.22)s->air_flags|=M11_LOAD_STEP;
    if(!(s->air_flags&M11_LOAD_STEP))s->measured_support+=.12*(sensed-s->measured_support);
    else s->measured_support*=.996;
    /* A shared, slowly drifting pressure and wind reference may agree
     * with itself. Compare predicted support to independently reconstructed
     * acceleration before allowing continued conversion. */
    double gap=fabs(expected*inv-s->measured_support);
    if(gap>.105){
        if(s->support_disagreement<30u)s->support_disagreement++;
    }else s->support_disagreement=0;
    if(s->support_disagreement>=30u)s->air_flags|=M11_SUPPORT;
    if(count(air_ok)<2u)s->air_flags|=M11_PRESSURE;
    side_load(s,in,c,checked);
    r->air_flags=s->air_flags;
    r->measured_support=s->measured_support;
    if(!valid(r->measured_support,-.8,1.6))return M11_AIRDATA;
    /* A missing or contradictory pitot majority cancels conversion. A
     * return uses the two remaining synthetic ground/wind estimates. */
    bool cancel=s->air_flags!=0u;
#if defined(OT_RATE_PID) && OT_RATE_PID
    if(s->managed&&s->return_requested)cancel=true;
#endif
    if(cancel&&!s->aborted){
        s->aborted=true;
        s->abort_frame=r->frame;
        s->abort_speed=bound(speed*inv,0.,80.);
        s->abort_height=r->target.altitude;
#if defined(OT_RATE_PID) && OT_RATE_PID
        s->abort_accel=r->target.acceleration;
        s->abort_climb=r->target.climb;
#endif
    }
    if(s->aborted){
        double t=(double)(r->frame-s->abort_frame)*F11_DT;
        double v=fmax(0.,s->abort_speed-1.2*t);
        r->target=F11Target{.speed=v,.acceleration=v>0.?-1.2:0.,.altitude=s->abort_height};
        r->phase=M11_ABORT;
#if defined(OT_RATE_PID) && OT_RATE_PID
        if(s->managed&&!f11_abort_reference(s,r))return M11_NO_EXIT;
#endif
    }
    c->measured=s->aborted?checked:air_ok;
    for(unsigned i=0;i<3;i++){
        F11Sense *m=&c->sense[i];
        /* At very small dynamic pressure adjacent ADC codes produce a
         * large relative velocity jump. Retain the raw pitot for detection,
         * but blend it in only as the independent axial reference rises.
         * The wind source remains a common dependency of all lanes. */
        double ref=c->reference[i],blend=in->raw_pitot?1.:smooth(ref,3.,8.);
        m->speed=s->aborted||blend==0.?ref:blend==1.?c->pitot[i]:
                 ref+blend*(c->pitot[i]-ref);
        m->wing_fraction=s->measured_support;
        m->inhibit_unloading=s->aborted;
        m->measured_vertical_load=(s->air_flags&(M11_SUPPORT|M11_LOAD_STEP))==M11_SUPPORT;
    }
    return M11_OK;
}
static unsigned actuators(M11Run *s,M11Candidates *c,M11Record *r,bool delayed_loss)
{
    const F11Actuators *actual=&s->plant.actual;
    r->tilt_min=F11_HALF_PI;
    for(unsigned j=0;j<6;j++){
        const unsigned bit=1u<<j;
        double now=actual->tilt[j],prior=s->previous.tilt[j];
        r->tilt_min=fmin(r->tilt_min,now);
        r->tilt_max=fmax(r->tilt_max,now);
        if(fabs(now-prior)<.000015&&fabs(s->last_command.tilt[j]-now)>.012){
            if(s->stuck[j]<8)s->stuck[j]++;
        }else s->stuck[j]=0;
        if(s->stuck[j]>=8u)s->jammed|=bit;
        double requested=s->last_command.thrust[j];
        if(requested>300.&&actual->thrust[j]<requested*.25){
            if(s->lost[j]<18)s->lost[j]++;
        }else s->lost[j]=0;
        /* Reachability for a 5 ms, first-order thrust response. Include
         * quantization and do not infer full failure above half authority.
         * This screen depends on the synthetic 20..250 ms time constants. */
        double before=round(s->previous.thrust[j]*2.)*.5;
        double measured=round(actual->thrust[j]*2.)*.5;
        double change=requested-before;
        double low=before+change*(change<0.?.222:.019);
        if(!delayed_loss&&requested>300.&&measured<low-4.&&measured<before-3.){
            if(s->decay[j]<3u)s->decay[j]++;
        }else s->decay[j]=0;
        if(s->lost[j]>=18u||(s->decay[j]>=3u&&measured<.90*requested&&measured<3400.))
            s->failed|=bit;
        /* Separate half-authority signature. Require a sustained plateau
         * despite higher demand. Do not identify a feed from one station. */
        double plateau=7000.*s->assumed_winding;
        if(requested>plateau+120.&&fabs(actual->thrust[j]-plateau)<12.&&
           fabs(actual->thrust[j]-s->previous.thrust[j])<1.5){
            if(s->plateau[j]<16u)s->plateau[j]++;
        }else s->plateau[j]=0;
        if(s->plateau[j]>=16u)r->shortfall|=bit;
    }
    for(unsigned j=0;j<4;j++){
        if(fabs(actual->surface[j]-s->previous.surface[j])<.00001&&
           fabs(s->last_command.surface[j]-actual->surface[j])>.02){
            if(s->surface[j]<10)s->surface[j]++;
        }else s->surface[j]=0;
        if(s->surface[j]>=10)s->stuck_surface|=1u<<j;
    }
    if(count(r->shortfall)>=2u&&!s->supply_lost){
        unsigned possible=15;
        for(unsigned j=0;j<6;j++)if(r->shortfall&(1u<<j)){
            unsigned pair=(1u<<f11_feed_id(s->layout,j,0))|(1u<<f11_feed_id(s->layout,j,1));
            possible&=pair;
        }
        if(count(possible)!=1u)return M11_EFFECTOR;
        s->supply_lost=possible;
        r->supply_lost=possible;
    }
    r->jammed=s->jammed;
    r->failed=s->failed;
    r->stuck_surface=s->stuck_surface;
    if(count(s->failed)+count(s->jammed)+count(s->stuck_surface)>1u)return M11_EFFECTOR;
    s->previous=*actual;
    for(unsigned i=0;i<3;i++){
        c->sense[i].supply_lost=s->supply_lost;
        c->sense[i].unavailable=s->failed;
        c->sense[i].jammed=s->jammed;
        c->sense[i].locked_surface=s->stuck_surface;
    }
    return M11_OK;
}
/* If hover is statically unattainable, investigate forward support at a
 * finite horizon. The experiment provides neither a landing route nor a
 * guaranteed safe continuation, even if it tracks the reduced reference. */
static unsigned exit_check(M11Run *s,const M11Input *in,M11Candidates *c,M11Record *r)
{
    if(s->supply_lost&&(s->failed||s->jammed||s->stuck_surface))return M11_NO_EXIT;
    if(s->jammed&&!in->hold_schedule){
        if(s->aborted||s->diverted)return M11_NO_EXIT;
        if(!s->fixed){
            double speed=0.;
            for(unsigned i=0;i<3;i++)if(c->measured&(1u<<i))speed+=along11(c->sense[i].nav.v,s->course);
            s->divert_speed=bound(speed/(double)count(c->measured),0.,80.);
            s->divert_height=r->target.altitude;
            s->fixed=true;
        }
        for(unsigned i=0;i<3;i++)c->sense[i].synchronize=true;
        r->target=F11Target{.speed=s->divert_speed,.altitude=s->divert_height};
        r->phase=M11_FIXED;
        return M11_OK;
    }
    if(!s->failed&&!s->supply_lost)return M11_OK;
    if(s->hover_need==0.){
        unsigned i=0;
        while(i<3u&&!(c->measured&(1u<<i)))i++;
        if(i==3u)return M11_NO_EXIT;
        const F11Sense *m=c->sense+i;
        F11Hover screen;
        bool solved=s->supply_lost?
            f11_supply_hover_at(m->mass,m->cg[0],m->cg[1],s->layout,s->supply_lost,
                                7000.,s->assumed_winding,&screen):
            f11_hover(m->mass,m->cg[0],m->cg[1],s->failed,7000.,&screen);
        if(!solved)return M11_NO_EXIT;
        r->hover_need=s->hover_need=screen.cap_required;
        /* A statically feasible allocation at high loading may have
         * little excess vertical authority during a climb. At low speed
         * investigate arresting the maneuver at a nearby height. */
        if(screen.attainable&&s->failed&&!in->force_return&&!s->aborted&&
           fabs(along11(m->nav.v,s->course))<5.&&m->speed<12.&&r->tilt_max<.25){
            s->holding=true;
            s->divert_frame=r->frame;
            s->divert_speed=fmax(0.,along11(m->nav.v,s->course));
            s->start_height=bound(-m->nav.p[2],0.,80.);
            s->start_climb=-m->nav.v[2];
            double reserve=F11_G*(7000./screen.cap_required-1.);
            if(reserve<.05)return M11_NO_EXIT;
            double brake=s->start_climb>0.?1.5:fmin(1.,.55*reserve);
            s->braking_time=fabs(s->start_climb)/brake;
            s->divert_height=s->start_height+.5*s->start_climb*s->braking_time;
            if(s->divert_height<-.01||s->divert_height>80.)return M11_NO_EXIT;
            s->divert_height=fmax(0.,s->divert_height);
        }
        if(!screen.attainable&&!in->force_return){
            if(s->aborted||along11(m->nav.v,s->course)<25.||m->speed<22.)return M11_NO_EXIT;
            s->diverted=true;
            s->divert_frame=r->frame;
            s->divert_speed=along11(m->nav.v,s->course);
#if F11_TRACK_PUBLICATION
            s->entry_acceleration=r->target.acceleration;
#endif
            s->divert_height=r->target.altitude;
        }
    }
    r->hover_need=s->hover_need;
    if(s->holding){
        if(s->aborted)return M11_NO_EXIT;
        for(unsigned i=0;i<3;i++){
            c->sense[i].inhibit_unloading=true;
            c->sense[i].retain=true;
        }
        double t=(double)(r->frame-s->divert_frame)*F11_DT;
        double vz=s->start_climb;
        double stop=s->braking_time;
        double u=t<stop?t/stop:1.;
        double h=t<stop?s->start_height+vz*t*(1.-.5*u):s->divert_height;
#if F11_TRACK_PUBLICATION
        /* A full braking step near standstill spends pitch authority just
         * when the retained configuration has little collective reserve.
         * Join the constant deceleration to a quadratic speed tail. */
        const double decel=.55,tail=2.;
        double entry=fmin(s->divert_speed,.5*decel*tail);
        double begin=(s->divert_speed-entry)/decel;
        double z=bound(1.-(t-begin)/tail,0.,1.);
        double forward=t<begin?s->divert_speed-decel*t:entry*z*z;
        double acceleration=t<begin?-decel:-2.*entry*z/tail;
#else
        double forward=fmax(0.,s->divert_speed-.55*t);
        double acceleration=forward>0.?-.55:0.;
#endif
        r->target=F11Target{.speed=forward,.acceleration=acceleration,
            .altitude=fmax(0.,h),.climb=vz*(1.-u)};
        r->phase=M11_RETAIN;
        return M11_OK;
    }
    if(!s->diverted)return M11_OK;
    if(s->aborted)return M11_NO_EXIT;
    double t=(double)(r->frame-s->divert_frame)*F11_DT;
    double change=31.-s->divert_speed;
    double duration=fmax(5.,fabs(change)*1.35);
    double u=bound(t/duration,0.,1.);
    r->target=F11Target{.speed=s->divert_speed+change*u*u*(3.-2.*u),
        .acceleration=6.*change*u*(1.-u)/duration,.altitude=s->divert_height};
#if F11_TRACK_PUBLICATION
    /* Match the incoming longitudinal acceleration instead of requesting
     * an instantaneous stop to a braking maneuver. The added velocity and
     * its derivative vanish at the end of this 5 s Hermite segment.
     * When initial acceleration opposes the new target the speed can
     * briefly move away from it. This is not a minimum-speed guarantee. */
    if(t<5.){
        double z=t/5.;
        r->target.speed+=s->entry_acceleration*t*(1.-z)*(1.-z);
        r->target.acceleration+=s->entry_acceleration*(1.-z)*(1.-3.*z);
    }
#endif
    r->phase=M11_FORWARD;
    return M11_OK;
}
unsigned m11_select_lane(M11Run *s,const M11Input *in,M11Candidates *c,M11Record *r,
                            const M11Network *link)
{
    unsigned available=0;
#if defined(OT_RATE_PID) && OT_RATE_PID
    F11Flight flight={};
    if(s->managed)flight=f11_flight_request(s,r);
#endif
    for(unsigned i=0;i<3;i++){
        unsigned bit=1u<<i;
        c->next[i]=s->law[i];
#if defined(OT_RATE_PID) && OT_RATE_PID
        if(!s->managed)ot_rate_frame(&c->next[i].rate,r->frame);
        else if(s->quarantined&bit)
            f11_reacquire(c->next+i,flight.request.intent,r->frame);
#endif
        /* Each lane may be monotone yet medoid switches can increase the
         * selected angle. Use the last published value as a common ceiling. */
        if(s->aborted||s->holding)c->next[i].tilt_ref=fmin(c->next[i].tilt_ref,s->last_command.tilt[0]);
        bool accepted=false;
        if(c->measured&bit){
#if defined(OT_RATE_PID) && OT_RATE_PID
            if(s->managed)
                accepted=f11_fly(c->next+i,c->sense+i,&r->target,&flight,c->action+i);
            else
#endif
            accepted=f11_control(c->next+i,c->sense+i,&r->target,c->action+i);
        }
        if(!accepted){
            s->quarantined|=bit;
            s->good[i]=0;
            continue;
        }
        if(in->command_fault&bit)c->action[i].command.thrust[0]+=550.;
        if(f11_recheck(&c->sense[i],&c->action[i]))available|=bit;
        else {s->quarantined|=bit;s->good[i]=0;}
    }
    if(count(available)<2u)return M11_CONTROL;
    M11Offer proposals[3]={};
    for(unsigned i=0;i<3;i++)if(available&(1u<<i)){
        proposals[i].command=c->action[i].command;
        proposals[i].nav=c->sense[i].nav;
        proposals[i].density=c->sense[i].density;
        proposals[i].speed=c->sense[i].speed;
    }
    unsigned eligible=available&~s->quarantined;
    /* A shadow lane has to match the entire healthy pair for 20 frames.
     * Never count two recovering lanes as each other's reference. */
    for(unsigned i=0;i<3;i++)if((available&s->quarantined)&(1u<<i)){
        unsigned a=(i+1u)%3u,b=(i+2u)%3u;
        M11Ballot pairwise;
        bool compatible=true;
#if defined(OT_RATE_PID) && OT_RATE_PID
        if(s->managed)compatible=f11_same_authority(c->action+i,c->action+a,true)&&
                                 f11_same_authority(c->action+i,c->action+b,true)&&
                                 f11_same_authority(c->action+a,c->action+b,true);
#endif
        if(!compatible||eligible!=(7u^(1u<<i))||!m11_pick(proposals,eligible,&pairwise)||
           !m11_pick(proposals,(1u<<i)|(1u<<a),&pairwise)||
           !m11_pick(proposals,(1u<<i)|(1u<<b),&pairwise))
            s->good[i]=0;
        else if(++s->good[i]>=20u){eligible|=1u<<i;s->quarantined&=~(1u<<i);}
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    if(s->managed){
        unsigned agreement=0;
        for(unsigned i=0;i<3;++i)for(unsigned j=i+1u;j<3;++j){
            unsigned both=(1u<<i)|(1u<<j);
            if((eligible&both)==both&&f11_same_authority(c->action+i,c->action+j,false))
                agreement|=both;
        }
        eligible=agreement;
        if(count(eligible)<2u)return M11_QUORUM;
    }
#endif
    M11Ballot ballot={};
    if(link){
        M11Receipt receipt={};
        if(!link->exchange(link->context,r->frame,eligible,proposals,&receipt))return M11_DELIVERY;
        /* A central simulation barrier rechecks complete-view agreement.
         * It is not a distributed atomic commit protocol or a safety credit. */
        const M11Ballot *reply=&receipt.ballot;
        if((reply->observed & ~eligible)||!m11_pick(proposals,reply->observed,&ballot)||
           reply->votes!=ballot.votes||reply->pairs!=ballot.pairs||reply->selected!=ballot.selected||
           !m11_commands_equal(&receipt.delivered,&proposals[ballot.selected].command))return M11_DELIVERY;
    }else if(!m11_pick(proposals,eligible,&ballot))return M11_QUORUM;
    r->primary=ballot.observed;
    r->votes=ballot.votes;
    r->selected=ballot.selected;
    unsigned pairs=ballot.pairs;
    for(unsigned i=0;i<3;i++){
        if(available&(1u<<i))s->law[i]=c->next[i];
        if(pairs==1&&!(r->votes&(1u<<i))&&!(s->quarantined&(1u<<i))){
            s->quarantined|=1u<<i;
            s->good[i]=0;
        }
    }
    r->action=c->action[r->selected];
#if defined(OT_RATE_PID) && OT_RATE_PID
    if(s->managed){
        for(unsigned i=0;i<3;++i)if(r->votes&(1u<<i)){
            const OtWingCommand *w=&c->action[i].wing;
            if(w->mode==OT_WING)r->wing_votes|=1u<<i;
            if(w->flags&OT_RETURN_LATCH)r->return_votes|=1u<<i;
        }
        if(count(r->wing_votes)>=2u)s->wing_frames++;
        /* A denied wing transfer must not merely change a mode label.
         * A majority of the accepted pair requests a braking profile for
         * the next frame. Existing fault exits always retain precedence. */
        if((r->phase==M11_OUTBOUND||r->phase==M11_CRUISE)&&
           !s->failed&&!s->supply_lost&&!s->jammed&&!s->stuck_surface&&
           count(r->return_votes)>=2u)s->return_requested=true;
    }
#endif
    r->limited=r->action.limited;
    r->iterations=r->action.iterations;
    r->air_mps=c->pitot[r->selected];
    r->independent_mps=c->reference[r->selected];
    for(unsigned j=0;j<4;j++)r->peak_residual=fmax(r->peak_residual,fabs(r->action.residual[j]));
    if(r->action.withheld>0.){
        s->governed++;
        s->withheld_mps+=F11_DT*r->action.withheld/c->sense[r->selected].mass;
        if(s->withheld_mps>.5)return M11_LIMIT;
    }
    if(r->limited){s->limited_ticks++;s->consecutive_limited++;}
    else s->consecutive_limited=0;
    if(s->consecutive_limited>40u)return M11_LIMIT;
    return M11_OK;
}
static unsigned enforce(M11Run *s,const M11Input *in,M11Record *r)
{
    G10Input sample={};
    double upper[6];
    for(unsigned j=0;j<6;j++){
        if((s->aborted||s->holding)&&r->action.command.tilt[j]>s->last_command.tilt[j])
            return M11_EFFECTOR;
        upper[j]=fmax(s->plant.actual.thrust[j],r->action.command.thrust[j]);
        sample.tilt[j]=s->plant.actual.tilt[j];
        sample.tilt_command[j]=s->last_command.tilt[j];
    }
    if(!f11_zone_power(s->layout,s->supply_lost,upper,sample.tilt,
                       r->independent_mps,sample.power_kw))return M11_POWER;
    for(unsigned j=0;j<4;j++){
        sample.power_kw[j]+=in->zone_extra_kw[j];
        r->zone_kw[j]=sample.power_kw[j];
        r->max_zone_kw=fmax(r->max_zone_kw,sample.power_kw[j]);
        s->energy_kwh+=sample.power_kw[j]*F11_DT/3600.;
    }
    r->energy_kwh=s->energy_kwh;
    r->detail=g10_step(&s->guard,r->frame,&sample);
    if(r->detail)return r->detail==G10_POWER||r->detail==G10_PEAK?M11_POWER:M11_EFFECTOR;
    if(s->energy_kwh>65.)return M11_ENERGY;
    return M11_OK;
}
/* Optional constant-sign course change over outbound, cruise and inbound.
 * On degraded references freeze the last tangent. Do not integrate a
 * fictitious continuation of the nominal path through an abort. */
void m11_route(M11Run *s,M11Record *r)
{
    F11Target *t=&r->target;
    if(!s->aborted&&!s->fixed&&!s->diverted&&!s->holding){
        double u=bound(((double)r->frame*F11_DT-37.)/39.,0.,1.);
        s->course=s->turn_rad*u*u*(3.-2.*u);
        t->course_rate=s->turn_rad*(6./39.)*u*(1.-u);
    }
    t->course=s->course;
    t->path_n=s->path_n;
    t->path_e=s->path_e;
    s->path_n+=t->speed*rm11_cos(t->course)*F11_DT;
    s->path_e+=t->speed*rm11_sin(t->course)*F11_DT;
}
static unsigned evaluate(M11Run *s,const M11Input *in,M11Record *r,const M11Network *link)
{
    F11Loads loads;
    if(!stimulus(in)||!f11_loads(&s->plant,&in->world,&loads))return M11_INPUT;
    if(in->frame!=s->next||s->next>=M11_FRAMES)return M11_SEQUENCE;
    if(!m11_reference(r->frame,in->cruise_mps,&r->target,&r->phase))return M11_INPUT;
#if defined(OT_RATE_PID) && OT_RATE_PID
    if(!f11_profile(s,in,r))return M11_INPUT;
#endif
    double rating=in->assumed_winding==0.?.5:in->assumed_winding;
    if(!s->next){
        s->turn_rad=in->turn_rad;
        s->assumed_winding=rating;
    }
    if(s->turn_rad!=in->turn_rad||s->assumed_winding!=rating)return M11_INPUT;
    M11Candidates c={};
    unsigned status=acquire(s,in,&loads,&c,r,link?link->offline:0u);
    if(status)return status;
    status=monitor_air(s,in,&c,r);
    if(status)return status;
    status=actuators(s,&c,r,in->delayed_loss);
    if(status)return status;
    status=exit_check(s,in,&c,r);
    if(status)return status;
    m11_route(s,r);
    status=m11_select_lane(s,in,&c,r,link);
    if(status)return status;
    status=enforce(s,in,r);
    if(status)return status;
    /* Record the accepted command, then integrate the real actuator states.
     * The following bounds are simulation validity checks, with direct
     * access to the plant. They are not credited as airborne protection. */
    s->last_command=r->action.command;
    if(!f11_integrate(&s->plant,&in->world,&r->action.command,in->substeps)||
       !f11_loads(&s->plant,&in->world,&loads))return M11_NUMERIC;
    double ang[3];
    euler11(s->plant.body.q,ang);
    r->roll=ang[0];r->pitch=ang[1];r->yaw=ang[2];r->alpha=loads.alpha;
    r->vertical_error=r->target.altitude+s->plant.body.p[2];
    r->track_speed=along11(s->plant.body.v,s->course);
    r->speed_error=r->target.speed-r->track_speed;
    r->cross_track=xt11(s->plant.body.p,s->path_n,s->path_e,s->course);
    if(fabs(r->roll)>.40||fabs(r->pitch)>.40||fabs(r->yaw)>.70||
       (loads.pressure>225.&&fabs(loads.alpha)>.265)||
       fabs(r->vertical_error)>5.||s->plant.body.p[2]>.75||
       fabs(s->plant.body.v[2])>5.||fabs(r->cross_track)>35.)return M11_ENVELOPE;
    s->next++;
    return M11_OK;
}
/* Compare distances on the host's flat address space without adding
 * lengths to addresses or ordering pointers to unrelated objects. */
static bool overlaps(const M11Run *bank,const void *p,size_t bytes)
{
    uintptr_t a=(uintptr_t)bank,b=(uintptr_t)p;
    return p&&(a<=b?b-a<sizeof *bank:a-b<bytes);
}

static bool disjoint_inputs(const M11Run *bank,const M11Input *in,const M11Network *link)
{
    if(overlaps(bank,in,sizeof *in))return false;
    if(!link)return true;
    return !overlaps(bank,link,sizeof *link)&&link->exchange&&link->offline<=7u&&
           !overlaps(bank,link->context,1u);
}

static unsigned stage(const M11Run *live,M11Run *pending,const M11Input *in,const M11Network *link)
{
    memcpy(pending,live,sizeof *pending);
    if(live->terminal)return live->terminal;
    M11Record r={.frame=live->next,.selected=M11_NONE};
    r.status=evaluate(pending,in,&r,link);
    if(r.status)memcpy(pending,live,sizeof *pending);
    pending->terminal=r.status;
    pending->last=r;
    return r.status;
}

unsigned m11_prepare(const M11Run *live,M11Run *pending,const M11Input *in,const M11Network *link)
{
    if(!live||!pending||!live->initialized||overlaps(live,pending,sizeof *pending)||
       !disjoint_inputs(live,in,link)||!disjoint_inputs(pending,in,link))return M11_INPUT;
    return stage(live,pending,in,link);
}

static unsigned run_path(M11Run *s,const M11Input *in,const M11Network *link)
{
    M11Run next;
    /* The local staging image cannot alias an input object owned by
     * our caller. Its first use is the complete copy in stage(). */
    if(!s||!s->initialized||!disjoint_inputs(s,in,link))return M11_INPUT;
    if(s->terminal)return s->terminal;
    unsigned status=stage(s,&next,in,link);
    if(!status)*s=next;
    else{
        s->terminal=status;
        s->last=next.last;
    }
    return status;
}

unsigned m11_step(M11Run *s,const M11Input *in)
{
    return run_path(s,in,NULL);
}
unsigned m11_step_connected(M11Run *s,const M11Input *in,const M11Network *link)
{
    if(!link)return M11_INPUT;
    return run_path(s,in,link);
}
