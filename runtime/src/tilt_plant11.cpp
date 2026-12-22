/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic vehicle. Unsteady wake, ground effect, contact, flexibility,
 * motor pitch mechanics, compressibility and stall hysteresis are absent. */
#include "tilt_internal.h"
#include "LiftCruisePlant.hpp"
#include <stddef.h>

void f11_defaults(F11World *w)
{
    if(w)*w=F11World{.mass=2400.,.rho=1.225,.lift_scale=1.,.drag_scale=1.,
        .thrust_tau=.045,.tilt_tau=.18,.tilt_rate=.45,.surface_tau=.05,.winding=.5};
}
static bool world_ok(const F11World *w)
{
    if(!w||!valid(w->mass,1600,3000)||!valid(w->rho,.7,1.5)||
       !valid(w->lift_scale,.3,1.6)||!valid(w->drag_scale,.4,2.)||
       !valid(w->tilt_tau,.08,.9)||!valid(w->tilt_rate,.08,.7)||
       !valid(w->winding,.2,.7)||!valid(w->thrust_tau,.02,.25)||!valid(w->surface_tau,.02,.4)||
       w->jammed>63||w->failed>63||w->stuck_surface>15||w->layout>1||w->supply_fault>15)return false;
    for(unsigned j=0;j<3;j++)
        if(!valid(w->cg[j],-.35,.35)||!valid(w->wind[j],-30.,30.)||
           !valid(w->moment[j],-20000.,20000.))return false;
    return true;
}
static bool body_ok(const O10Truth *x)
{
    double norm=0.;
    for(unsigned j=0;j<4;j++)norm+=x->q[j]*x->q[j];
    if(!valid(norm,.9999,1.0001))return false;
    for(unsigned j=0;j<3;j++)if(!valid(x->p[j],-5000.,j==0?10000.:5000.)||
        !valid(x->v[j],-120.,120.)||!valid(x->omega[j],-4.,4.))return false;
    return true;
}
bool f11_reset(F11Plant *plant,const F11World *w)
{
    if(!plant||!world_ok(w))return false;
    *plant=F11Plant{};
    plant->body.q[0]=1.;
    plant->body.specific_force[2]=-F11_G;
    for(unsigned i=0;i<6;i++)plant->actual.thrust[i]=w->mass*F11_G/6.;
    return true;
}

static void aero(const F11Plant *p,const F11World *w,F11Loads *l)
{
    double relative[3],v[3];
    for(unsigned i=0;i<3;i++)relative[i]=p->body.v[i]-w->wind[i];
    rotate11(p->body.q,relative,true,v);
    const double u=v[0],side=v[1],down=v[2];
    const double plane=rm11_hypot(u,down);
    l->speed=rm11_hypot(plane,side);
    l->alpha=u>0.?rm11_atan2(down,u):0.;
    l->beta=rm11_atan2(side,fmax(.1,plane));
    l->pressure=u>0.?.5*w->rho*u*u:0.;
    double qS=l->pressure*14.;
    const double *surface=p->actual.surface,*rate=p->body.omega;
    double alpha=l->alpha;
    /* Piecewise post-stall decay for sensitivity tests only. */
    double separation=smooth(fabs(alpha),.245,.60);
    double cl=bound(.22+4.*alpha,-.9,1.20)*(1.-.63*separation)*w->lift_scale;
    double cd=(.04+.065*cl*cl+.34*separation)*w->drag_scale;
    l->cl=cl;
    l->lift=qS*cl;
    l->drag=qS*cd;
    double d=.5*w->rho*l->speed*w->drag_scale;
    double sa=rm11_sin(alpha),ca=rm11_cos(alpha);
    l->aero[0]=l->lift*sa-l->drag*ca-d*.95*u;
    l->aero[1]=-.40*qS*l->beta-d*2.7*side;
    l->aero[2]=-l->lift*ca-l->drag*sa-d*2.5*down;
    double k=.5/fmax(8.,u);
    l->aero_moment[0]=qS*10.*(.08*(surface[0]-surface[1])-.06*l->beta-.35*rate[0]*10.*k);
    l->aero_moment[1]=qS*1.4*(-.38*alpha+.22*(surface[2]+surface[3])-7.*rate[1]*1.4*k);
    l->aero_moment[2]=qS*10.*(.12*l->beta+.06*(surface[2]-surface[3])-.22*rate[2]*10.*k);
    /* Shift the aerodynamic reference from the geometric origin to CG. */
    for(unsigned j=0;j<3;j++){
        unsigned a=(j+1u)%3u,b=(j+2u)%3u;
        l->aero_moment[j]+=w->cg[b]*l->aero[a]-w->cg[a]*l->aero[b];
    }
}
static void wrench(const F11Plant *p,const F11World *w,F11Loads *l,bool fixed_axes=false)
{
    aero(p,w,l);
    for(unsigned i=0;i<3;i++){
        l->force[i]=l->aero[i];
        l->moment[i]=l->aero_moment[i]+w->moment[i];
    }
    for(unsigned i=0;i<6;i++){
        // Independent station order for the fixed-axis comparison.
        static constexpr double fixed_x[]={1.6,1.6,-1.6,-1.6,-1.,-1.};
        static constexpr double fixed_y[]={-2.4,2.4,-2.4,2.4,-1.8,1.8};
        static constexpr double fixed_torque[]={.08,-.08,-.08,.08,.08,-.08};
        const double x=(fixed_axes?fixed_x[i]:station_x[i])-w->cg[0];
        const double y=(fixed_axes?fixed_y[i]:station_y[i])-w->cg[1];
        const double torque=fixed_axes?fixed_torque[i]:reaction[i];
        const double t=p->actual.thrust[i],a=p->actual.tilt[i];
        const double X=t*rm11_sin(a),Z=-t*rm11_cos(a);
        l->force[0]+=X;
        l->force[2]+=Z;
        l->moment[0]+=y*Z-torque*X;
        l->moment[1]+=-w->cg[2]*X-x*Z;
        l->moment[2]+=-y*X-torque*Z;
    }
}
bool f11_loads(const F11Plant *p,const F11World *w,F11Loads *out)
{
    if(!p||!world_ok(w)||!out||!body_ok(&p->body)||!f11_bounds(&p->actual))return false;
    wrench(p,w,out);
    return true;
}
static void rate(const F11Plant *p,const F11World *w,const F11Actuators *cmd,F11Plant *dot,bool fixed_axes,
                 const ExternalLoads* extra)
{
    F11Loads l;
    wrench(p,w,&l,fixed_axes);
    if(extra)for(unsigned j=0;j<3;j++){
        l.force[j]+=extra->force[j];
        l.moment[j]+=extra->moment[j];
    }
    const double *q=p->body.q,*om=p->body.omega;
    double acc[3];
    rotate11(q,l.force,false,acc);
    dot->body.q[0]=-.5*(q[1]*om[0]+q[2]*om[1]+q[3]*om[2]);
    for(unsigned j=0;j<3;j++){
        const unsigned a=(j+1u)%3u,b=(j+2u)%3u;
        dot->body.p[j]=p->body.v[j];
        dot->body.v[j]=acc[j]/w->mass+(j==2?F11_G:0.);
        dot->body.q[j+1]=.5*(q[0]*om[j]+q[a+1]*om[b]-q[b+1]*om[a]);
        dot->body.omega[j]=(l.moment[j]+(inertia[a]-inertia[b])*om[a]*om[b])/inertia[j];
    }
    for(unsigned j=0;j<6;j++){
        double cap=f11_cap_at(w->layout,w->supply_fault,j,w->winding);
        double t=(w->failed&(1u<<j))?0.:fmin(cmd->thrust[j],cap);
        dot->actual.thrust[j]=(t-p->actual.thrust[j])/w->thrust_tau;
        double drive=(cmd->tilt[j]-p->actual.tilt[j])/w->tilt_tau;
        dot->actual.tilt[j]=(w->jammed&(1u<<j))?0.:bound(drive,-w->tilt_rate,w->tilt_rate);
    }
    for(unsigned j=0;j<4;j++){
        double drive=(cmd->surface[j]-p->actual.surface[j])/w->surface_tau;
        dot->actual.surface[j]=(w->stuck_surface&(1u<<j))?0.:bound(drive,-2.5,2.5);
    }
}
static void add(F11Plant *p,const F11Plant *d,double dt)
{
    for(unsigned j=0;j<3;j++){
        p->body.p[j]+=dt*d->body.p[j];
        p->body.v[j]+=dt*d->body.v[j];
        p->body.omega[j]+=dt*d->body.omega[j];
    }
    for(unsigned j=0;j<4;j++){
        p->body.q[j]+=dt*d->body.q[j];
        p->actual.surface[j]+=dt*d->actual.surface[j];
    }
    for(unsigned j=0;j<6;j++){
        p->actual.thrust[j]+=dt*d->actual.thrust[j];
        p->actual.tilt[j]+=dt*d->actual.tilt[j];
    }
}
bool f11_integrate(F11Plant *p,const F11World *w,const F11Actuators *cmd,unsigned substeps)
{
    return f11_integrate_us(p,w,cmd,F11_FRAME_US,substeps);
}
static bool integrate(F11Plant *p,const F11World *w,const F11Actuators *cmd,
                      unsigned duration_us,unsigned substeps,bool fixed_axes,const ExternalLoads* extra=nullptr)
{
    if(!p||!world_ok(w)||!body_ok(&p->body)||!f11_bounds(&p->actual)||
       !f11_bounds(cmd)||!duration_us||duration_us>F11_FRAME_US||
       !substeps||substeps>16u)return false;
    const double seconds=duration_us==F11_FRAME_US?F11_DT:(double)duration_us/1000000.;
    const double h=seconds/(double)substeps;
    F11Plant next=*p;
    for(unsigned i=0;i<substeps;i++){
        F11Plant x=next,d;
        rate(&x,w,cmd,&d,fixed_axes,extra);
        add(&next,&d,h/6.);
        for(unsigned j=0;j<3;j++){
            F11Plant trial=x;
            add(&trial,&d,j==2u?h:.5*h);
            rate(&trial,w,cmd,&d,fixed_axes,extra);
            add(&next,&d,j==2u?h/6.:h/3.);
        }
        if(!body_ok(&next.body)||!f11_bounds(&next.actual))return false;
        double norm=0.;
        for(unsigned j=0;j<4;j++)norm+=next.body.q[j]*next.body.q[j];
        norm=sqrt(norm);
        for(unsigned j=0;j<4;j++)next.body.q[j]/=norm;
    }
    F11Loads l;
    wrench(&next,w,&l,fixed_axes);
    for(unsigned j=0;j<3;j++)next.body.specific_force[j]=(l.force[j]+(extra?extra->force[j]:0.))/w->mass;
    *p=next;
    return true;
}

bool augmented_step(F11Plant& p,const F11World& w,const F11Actuators& cmd,const ExternalLoads& extra)
{
    for(unsigned j=0;j<3;j++)
        if(!valid(extra.force[j],-200000.,200000.)||!valid(extra.moment[j],-200000.,200000.))
            return false;
    return integrate(&p,&w,&cmd,F11_FRAME_US,4u,false,&extra);
}

bool f11_integrate_us(F11Plant *p,const F11World *w,const F11Actuators *cmd,
                      unsigned duration_us,unsigned substeps)
{
    return integrate(p,w,cmd,duration_us,substeps,false);
}

bool lift_cruise_step(F11Plant& p,const F11World& w,const F11Actuators& cmd,unsigned substeps)
{
    if (w.jammed)
        return false;
    for (unsigned j=0;j<F11_STATIONS;++j) {
        const double angle=j<4u?0.:F11_HALF_PI;
        if (p.actual.tilt[j]!=angle || cmd.tilt[j]!=angle)
            return false;
    }
    return integrate(&p,&w,&cmd,F11_FRAME_US,substeps,true);
}
