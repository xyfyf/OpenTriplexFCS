/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic, local path-tracking transition. Only measured/estimated
 * variables and a reference enter this law. No fault-injection interface. */
#include "tilt_internal.h"
#include <stddef.h>

static bool inputs(const F11Law *s,const F11Sense *m,const F11Target *r)
{
    if(!s||!m||!r||!f11_bounds(&m->feedback)||s->steps>=V11_MAX_FRAMES||
       !valid(s->speed_i,-.75,.75)||!valid(s->height_i,-1.,1.)||
       !valid(s->crab,-.18,.18)||!valid(s->pitch_ref,-.24,.24)||!valid(s->roll_ref,-.24,.24)||
       !valid(s->tilt_ref,0.,F11_HALF_PI)||!valid(m->speed,0.,100.)||
       !valid(m->winding,m->supply_lost?.20:0.,.70)||!valid(m->mass,1600.,3000.)||!valid(m->density,.7,1.5)||
       !valid(m->wing_fraction,-1.,2.)||m->unavailable>63||m->jammed>63||
       m->locked_surface>15||m->supply_lost>15||m->layout>1||!valid(r->altitude,0.,80.)||!valid(r->climb,-4.,4.)||
       !valid(r->course,-.53,.53)||!valid(r->course_rate,-.03,.03)||
       !valid(r->path_n,-5000.,10000.)||!valid(r->path_e,-5000.,5000.)||
       !valid(r->speed,0.,80.)||!valid(r->acceleration,-3.,3.))return false;
    const C10Estimate *e=&m->nav;
    double n=0.;
    for(unsigned i=0;i<4;i++)n+=e->q[i]*e->q[i];
    if(!valid(n,.9999,1.0001))return false;
    for(unsigned i=0;i<3;i++)if(!valid(e->p[i],-5000.,i==0?10000.:5000.)||
       !valid(e->v[i],-100.,100.)||!valid(e->omega[i],-2.,2.)||
       !valid(m->wind[i],-30.,30.)||!valid(m->cg[i],-.35,.35))return false;
    return true;
}

static double rate_limit(double actual,double goal,double rate)
{
    return actual+bound(goal-actual,-rate*F11_DT,rate*F11_DT);
}
typedef struct {
    double rpy[3],air[3],qS,alpha,beta,along,up,wing,side;
} Est;
/* Restricted linear wing estimate. The plant separately includes post-stall
 * decay, shifted CG, nonlinear drag and actual actuator dynamics. */
static void atmosphere(const F11Sense *m,Est *e)
{
    euler11(m->nav.q,e->rpy);
    double v[3];
    for(unsigned i=0;i<3;i++)v[i]=m->nav.v[i]-m->wind[i];
    rotate11(m->nav.q,v,true,e->air);
    double u=m->speed;
    e->qS=.5*m->density*u*u*14.;
    e->alpha=rm11_atan2(e->air[2],fmax(1.,e->air[0]));
    e->beta=rm11_atan2(e->air[1],fmax(1.,rm11_hypot(e->air[0],e->air[2])));
    double cl=bound(.22+4.*e->alpha,-.9,1.2);
    double drag=e->qS*(.04+.065*cl*cl);
    double lift=e->qS*cl;
    double sa=rm11_sin(e->alpha),ca=rm11_cos(e->alpha),d=.5*m->density*rm11_hypot(u,e->air[2]);
    double force[3]={lift*sa-drag*ca-d*.95*e->air[0],
                     -.4*e->qS*e->beta-d*2.7*e->air[1],
                     -lift*ca-drag*sa-d*2.5*e->air[2]};
    double ned[3];
    rotate11(m->nav.q,force,false,ned);
    e->along=force[0];
    e->side=force[1];
    e->up=-force[2];
    e->wing=-ned[2];
}

static void longitudinal(F11Law *s,const F11Sense *m,const F11Target *r,
                         const Est *e,double climb_accel,F11Action *y)
{
    double u=m->speed,theta=e->rpy[1];
    double velocity=along11(m->nav.v,r->course);
    double v_error=r->speed-velocity;
    double h_error=r->altitude+m->nav.p[2];
    double vertical=r->climb+m->nav.v[2];
    double a=bound(r->acceleration+.72*v_error+s->speed_i,-2.1,2.5);
    double feedback=1.40*h_error+2.05*vertical+s->height_i;
    double az=bound(climb_accel==0.?feedback:feedback+climb_accel,-2.,2.);
    if(fabs(v_error)<1.6&&fabs(a)<2.1&&fabs(s->residual[0])<150.)
        s->speed_i=bound(s->speed_i+.12*F11_DT*v_error,-.75,.75);
    if(fabs(h_error)<1.5&&fabs(az)<2.&&fabs(s->residual[0])<150.)
        s->height_i=bound(s->height_i+.32*F11_DT*h_error,-1.,1.);
    double vertical_force=m->mass*(F11_G+az)/fmax(.90,rm11_cos(e->rpy[0]));
    double cl=bound(.22+4.*e->alpha,-.9,1.2);
    double drag=e->qS*(.04+.065*cl*cl+.95/14.);
    double forward=m->mass*a+drag;
    /* Blend the angle of attack required for wing support with a low-speed
     * schedule. Account for the upward component of forward thrust. */
    double gamma=rm11_atan2(m->wind[2]-m->nav.v[2],fmax(10.,velocity-along11(m->wind,r->course)));
    /* If measured support conflicts with both speed paths, obtain a
     * bounded equivalent wing dynamic pressure from vertical load and
     * local angle of attack. Never divide by vanishing lift at low speed. */
    double lift_qS=e->qS;
    if(m->measured_vertical_load&&cl>.18&&m->wing_fraction>.12){
        double inferred=bound(m->wing_fraction*m->mass*F11_G/cl,.25*e->qS,1.45*e->qS);
        lift_qS+=smooth(m->wing_fraction,.12,.4)*(inferred-lift_qS);
        u=sqrt(lift_qS/(7.*m->density));
    }
    double wing_cl=(vertical_force-fmax(0.,forward)*rm11_tan(theta))/fmax(1000.,lift_qS);
    double wing_pitch=gamma+bound((wing_cl-.22)/4.,-.08,.215);
    /* Equivalent speed scales the support schedule by qS / weight.
     * The same airspeed can give very different lift margins. */
    double equivalent=u*sqrt((m->density/1.225)*(2400./m->mass));
    /* During a deceleration start reloading the rotors earlier. This
     * preserves roll/yaw moment authority as forward thrust approaches idle. */
    double reload=smooth(-r->acceleration,.05,1.);
    double weight=smooth(equivalent,40.,57.+3.*reload);
    double pitch=(1.-weight)*.072*smooth(equivalent,10.,42.)+weight*wing_pitch;
    /* With no negative tilt, braking at low speed needs nose-up attitude. */
    if(forward<0.){
        /* Search the first feasible braking attitude. Remain on the
         * increasing-force branch. Never assume negative rotor thrust. */
        double best=0.,choice=pitch;
        double hi=fmax(pitch,fmin(gamma+.215,.205));
        for(unsigned j=0;j<=24u;j++){
            double trial=pitch+(hi-pitch)*((double)j/24.);
            double c=bound(.22+4.*(trial-gamma),-.9,1.2);
            double usable=vertical_force-lift_qS*c;
            if(usable<.10*vertical_force)break;
            double resistance=e->qS*(.04+.065*c*c+.95/14.)+usable*rm11_tan(trial);
            if(j>0u&&resistance<=best)break;
            if(resistance>=-m->mass*a){
                if(j>0u)choice+=(trial-choice)*bound((-m->mass*a-best)/(resistance-best),0.,1.);
                break;
            }
            choice=trial;
            best=resistance;
        }
        pitch=choice;
    }
    pitch=bound(pitch,-.18,.21);
    double low_speed=fabs(velocity);
    if(m->inhibit_unloading&&low_speed<12.&&s->tilt_ref<.01){
        /* Below the conversion regime use pitch in both directions to
         * arrest residual speed without re-tilting the nacelles. */
        double low=bound(-rm11_atan2(m->mass*a,fmax(1000.,vertical_force)),-.12,.19);
        pitch+=(low-pitch)*(1.-smooth(low_speed,5.,12.));
    }
    double fixed=0.;
    if(m->synchronize){
        for(unsigned i=0;i<6;i++)if(m->jammed&(1u<<i))fixed=m->feedback.tilt[i];
        /* Balance the force normal to the fixed thrust axis. The finite
         * angular search is a local trim candidate. Bounds below still
         * reject excursions and excessive control residuals. */
        double lo=-.16,hi=.21;
        for(unsigned k=0;k<18;k++){
            double trial=.5*(lo+hi);
            double lift=lift_qS*bound(.22+4.*(trial-gamma),-.9,1.2);
            double normal=(vertical_force-lift)*rm11_sin(fixed-trial)-forward*rm11_cos(fixed-trial);
            if(normal>0.)lo=trial;
            else hi=trial;
        }
        pitch=.5*(lo+hi);
    }
    double filtered=s->pitch_ref+.075*(pitch-s->pitch_ref);
    s->pitch_ref=rate_limit(s->pitch_ref,filtered,.32);
    double predicted=lift_qS*bound(.22+4.*(pitch-gamma),-.9,1.2);
    double remaining=fmax(0.,vertical_force-predicted);
    double tilt=bound(pitch+rm11_atan2(forward,fmax(5.,remaining)),0.,F11_HALF_PI);
    if(weight>=1.&&forward>300.)tilt=F11_HALF_PI;
    /* Unloading needs independent evidence of load transfer. The limit is
     * also applied if all three dynamic pressure channels agree with a fault. */
    double max_tilt=.55+smooth(m->wing_fraction,.20,.90)*(F11_HALF_PI-.55);
    if(m->inhibit_unloading)max_tilt=fmin(max_tilt,s->tilt_ref);
    tilt=fmin(tilt,max_tilt);
    s->tilt_ref=m->synchronize?fixed:bound(rate_limit(s->tilt_ref,tilt,.34),0.,F11_HALF_PI);
    double actual=0.;
    for(unsigned i=0;i<6;i++)actual+=m->feedback.tilt[i]/6.;
    double axis=actual-theta;
    double support=m->measured_vertical_load?m->wing_fraction*F11_G*m->mass:e->wing;
    double by_up=(vertical_force-support)/fmax(.12,rm11_cos(axis));
    double by_forward=forward/fmax(.10,rm11_sin(axis));
    double transfer=smooth(axis,.65,1.38);
    y->force_goal=bound((1.-transfer)*by_up+transfer*by_forward,0.,42000.);
    y->pitch_ref=s->pitch_ref;
    y->tilt_ref=s->tilt_ref;
    y->demand[0]=y->force_goal;
    for(unsigned i=0;i<6;i++)
        y->command.tilt[i]=(m->jammed&(1u<<i))?m->feedback.tilt[i]:s->tilt_ref;
}

static void attitude(F11Law *s,const F11Sense *m,const F11Target *r,const Est *e,F11Action *y)
{
    const double *om=m->nav.omega;
    /* Signed cross-track coordinates in the tangent frame. The feed-forward
     * acceleration follows the planned course, not the sensed yaw. */
    double error=xt11(m->nav.p,r->path_n,r->path_e,r->course);
    double drift=across11(m->nav.v,r->course);
    double wind_perp=across11(m->wind,r->course);
    double relative=r->speed-along11(m->wind,r->course);
    /* Keep ground course and body yaw distinct. The correction is bounded
     * and fades out in hover. Use the same 1.4 m/s^2 bank-authority limit. */
    double goal=m->fixed_heading?0.:smooth(r->speed,15.,35.)*rm11_atan2(-wind_perp,fmax(16.,relative));
    /* A crosswind toward the center of the turn can carry part of the
     * required lateral acceleration. Estimate that side force for a
     * track-aligned fuselage and limit the resulting intentional sideslip. */
    double curvature=r->speed*r->course_rate;
    if(curvature*wind_perp>0.){
        double air=fmax(16.,relative);
        double assist=.5*m->density*air*(.40*14.+2.7)*fabs(wind_perp)/m->mass;
        double keep=fmin(.60,.45*fabs(curvature)/(.10+assist))*smooth(fabs(curvature),.2,.85);
        goal*=1.-keep;
    }
    goal=bound(goal,fmax(-.18,-.64-r->course),fmin(.18,.64-r->course));
    s->crab=rate_limit(s->crab,goal,.024);
    y->yaw_ref=r->course+s->crab;
    double slip=e->rpy[2]-r->course;
    double side=e->side/m->mass+r->acceleration*rm11_sin(slip);
    double lateral=bound(r->speed*r->course_rate-.36*error-1.1*drift-side,-1.4,1.4);
    s->roll_ref=rate_limit(s->roll_ref,rm11_atan2(lateral,F11_G),.30);
    y->roll_ref=s->roll_ref;
    double directional=smooth(m->speed,12.,32.);
    double rate=r->course_rate*rm11_cos(e->rpy[1]);
    double accel[3]={36.*(s->roll_ref-e->rpy[0])-10.*(om[0]+r->course_rate*rm11_sin(e->rpy[1])),
                     36.*(s->pitch_ref-e->rpy[1])-10.*(om[1]-rate*rm11_sin(e->rpy[0])),
                     -(1.08+2.72*directional)*(e->rpy[2]-y->yaw_ref)
                     -(1.8+1.4*directional)*(om[2]-rate*rm11_cos(e->rpy[0]))};
    for(unsigned i=0;i<3;i++){
        unsigned j=(i+1)%3,k=(i+2)%3;
        y->demand[i+1]=inertia[i]*accel[i]+(inertia[k]-inertia[j])*om[j]*om[k];
    }
}
static bool allocate(const F11Sense *m,const Est *e,const F11Effort *request,F11Action *y)
{
    F11Problem p={0};
    double qs=e->qS,k=.5/fmax(8.,m->speed);
    const double *om=m->nav.omega,*cg=m->cg;
    double bias[3]={
        qs*10.*(-.06*e->beta-.35*om[0]*10.*k)+cg[1]*e->up+cg[2]*e->side,
        qs*1.4*(-.38*e->alpha-7.*om[1]*1.4*k)-cg[2]*e->along-cg[0]*e->up,
        qs*10.*(.12*e->beta-.22*om[2]*10.*k)+cg[1]*e->along-cg[0]*e->side
    };
    p.target[0]=y->demand[0];
    for(unsigned j=0;j<3;j++)p.target[j+1]=y->demand[j+1]-bias[j];
    for(unsigned j=0;j<6;j++){
        double angle=m->feedback.tilt[j],sn=rm11_sin(angle),cs=rm11_cos(angle);
        double arm=station_y[j]-cg[1];
        p.b[0][j]=1.;
        p.b[1][j]=-arm*cs-reaction[j]*sn;
        p.b[2][j]=(station_x[j]-cg[0])*cs-cg[2]*sn;
        p.b[3][j]=-arm*sn+reaction[j]*cs;
        p.hi[j]=m->unavailable&(1u<<j)?0.:f11_cap_at(m->layout,m->supply_lost,j,m->winding);
        p.preference[j]=bound(y->force_goal/6.,0.,p.hi[j]);
    }
    p.b[1][6]=.8*qs;
    p.b[1][7]=-.8*qs;
    p.b[2][8]=p.b[2][9]=.308*qs;
    p.b[3][8]=.6*qs;
    p.b[3][9]=-.6*qs;
    for(unsigned j=0;j<4;j++){
        p.lo[6+j]=-.6;
        p.hi[6+j]=.6;
        if(m->locked_surface&(1u<<j))
            p.lo[6+j]=p.hi[6+j]=m->feedback.surface[j];
    }
    if(m->retain){
        double lo,hi;
        if(!f11_collective(&p,&lo,&hi)||p.target[0]<lo)return false;
        for(unsigned j=0;j<6;j++)p.preference[j]=bound(m->feedback.thrust[j],0.,p.hi[j]);
        /* Penalize rapid changes about measured thrust. Keep a small
         * interior guard against changes of LP vertex across noisy lanes. */
        hi-=.008*(hi-lo);
        if(p.target[0]>hi){
            y->withheld=p.target[0]-hi;
            p.target[0]=y->force_goal=y->demand[0]=hi;
        }
    }
    if(request){
        /* Intersect the existing box with each local slew bound. A failed
         * station is forced off immediately. Saturating the final solution
         * instead would invalidate both the optimum and the residual. */
        for(unsigned j=0;j<6;j++){
            if(request->step>0.&&!(m->unavailable&(1u<<j))){
                double last=request->previous[j];
                if(!valid(last,0.,7000.))return false;
                p.lo[j]=fmax(p.lo[j],last-request->step);
                p.hi[j]=fmin(p.hi[j],last+request->step);
            }
            p.preference[j]=bound(m->feedback.thrust[j],0.,p.hi[j]);
        }
        for(unsigned i=0;i<4;i++){
            double divisor=request->divisor[i];
            if(!valid(divisor,.1,1000.))return false;
            p.target[i]/=divisor;
            for(unsigned j=0;j<F11_EFFECTORS;j++)p.b[i][j]/=divisor;
        }
    }
    double x[F11_EFFECTORS];
    if(!f11_allocate(&p,x,y->residual,&y->iterations))return false;
    for(unsigned i=0;i<6;i++)y->command.thrust[i]=x[i];
    for(unsigned i=0;i<4;i++){
        y->command.surface[i]=x[i+6];
        /* Keep the original alarm thresholds in physical units. */
        if(request)y->residual[i]*=request->divisor[i];
        if(fabs(y->residual[i])>(i==3?50.:150.))y->limited|=1u<<i;
    }
    return f11_bounds(&y->command);
}
bool f11_control(F11Law *state,const F11Sense *m,const F11Target *target,F11Action *out)
{
    return f11_control_profile(state,m,target,0.,out);
}
static bool control(F11Law *state,const F11Sense *m,const F11Target *target,
                    double climb_accel,const F11Effort *request,F11Action *out)
{
    if(!out||!valid(climb_accel,-.5,.5)||!inputs(state,m,target))return false;
    Est e;
    atmosphere(m,&e);
    if(fabs(e.rpy[0])>.44||fabs(e.rpy[1])>.44||fabs(e.rpy[2])>.8)return false;
    F11Law next=*state;
    F11Action result={0};
    if(request){
        if(m->retain||m->jammed||m->synchronize||!valid(request->step,0.,7000.)||
           !valid(request->demand[0],0.,42000.))return false;
        /* The straight-line profile integrators are frozen. This experiment
         * never blends the new wrench back into normal path tracking. */
        next.pitch_ref=next.roll_ref=next.tilt_ref=next.crab=0.;
        for(unsigned i=0;i<4;i++){
            if(!valid(request->demand[i],-1.e6,1.e6))return false;
            result.demand[i]=request->demand[i];
        }
        result.force_goal=request->demand[0];
    }else{
        longitudinal(&next,m,target,&e,climb_accel,&result);
        attitude(&next,m,target,&e,&result);
    }
    if(!allocate(m,&e,request,&result))return false;
    if(result.withheld>0.)next.height_i=fmin(next.height_i,state->height_i);
    next.steps++;
    for(unsigned i=0;i<4;i++){
        next.last[i]=result.demand[i];
        next.residual[i]=result.residual[i];
    }
    *state=next;
    *out=result;
    return true;
}
bool f11_control_profile(F11Law *state,const F11Sense *m,const F11Target *target,
                         double climb_accel,F11Action *out)
{
    return control(state,m,target,climb_accel,NULL,out);
}
bool f11_control_effort(F11Law *state,const F11Sense *m,const F11Target *target,
                        const F11Effort *request,F11Action *out)
{
    return request&&control(state,m,target,0.,request,out);
}
