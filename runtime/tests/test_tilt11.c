/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "tilt11.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Assertions required
#endif

static void close_to(double a,double b,double tol){assert(fabs(a-b)<=tol);}

static void static_capability(void)
{
    F11Hover result;
    const double caps[]={7845.32,7777.687931034484,7845.32};
    assert(f11_hover(2400.,0.,0.,0,7000.,&result));
    close_to(result.cap_required,2400.*F11_G/6.,1.e-7);
    assert(result.attainable);
    for(unsigned i=0;i<6;i++){
        unsigned loss=1u<<i;
        assert(f11_hover(2400.,0.,0.,loss,7000.,&result));
        assert(!result.attainable);
        close_to(result.cap_required,caps[i%3],1.e-6);
        close_to(result.lower_bound,result.cap_required,1.e-6);
        assert(result.thrust[i]==0.);
        double margin=result.cap_required;
        assert(f11_hover(2400.,0.,0.,loss,margin,&result)&&result.attainable);
        assert(f11_hover(2400.,0.,0.,loss,margin-.001,&result)&&!result.attainable);
    }
    assert(!f11_hover(NAN,0.,0.,0,7000.,&result));
    assert(!f11_hover(2400.,0.,0.,3u,7000.,&result));
    assert(!f11_hover(2400.,0.,0.,1u,7000.,NULL));
    puts("Static capacity: primal and dual agree. All six losses infeasible at 7000 N.");
}
static void forces(void)
{
    F11World w;
    F11Plant p;
    F11Loads l;
    f11_defaults(&w);
    assert(f11_reset(&p,&w)&&f11_loads(&p,&w,&l));
    close_to(l.force[2],-2400.*F11_G,1.e-9);
    for(unsigned j=0;j<3;j++)close_to(l.moment[j],0.,1.e-9);
    for(unsigned i=0;i<6;i++)p.actual.tilt[i]=F11_HALF_PI;
    assert(f11_loads(&p,&w,&l));
    close_to(l.force[2],0.,1.e-8);
    close_to(l.force[0],2400.*F11_G,1.e-8);
    p.actual=(F11Actuators){0};
    p.actual.thrust[0]=2000.;
    assert(f11_loads(&p,&w,&l));
    close_to(l.moment[0],8000.,1.e-8);
    close_to(l.moment[1],1400.,1.e-8);
    close_to(l.moment[2],160.,1.e-8);
    p.actual.tilt[0]=F11_HALF_PI;
    assert(f11_loads(&p,&w,&l));
    close_to(l.moment[0],-160.,1.e-8);
    close_to(l.moment[1],0.,1.e-8);
    close_to(l.moment[2],8000.,1.e-8);
    p.actual=(F11Actuators){0};
    p.body.v[0]=60.;
    assert(f11_loads(&p,&w,&l));
    close_to(l.pressure,.5*w.rho*3600.,1.e-8);
    close_to(l.lift,.22*14.*l.pressure,1.e-8);
    assert(l.force[0]<0.&&l.force[2]<0.);
    p.body.v[2]=60.*tan(.245);
    assert(f11_loads(&p,&w,&l));
    double peak=l.cl;
    p.body.v[2]=60.*tan(.6);
    assert(f11_loads(&p,&w,&l)&&l.cl<.5*peak);
    p.body.v[2]=0.;
    w.wind[0]=60.;
    assert(f11_loads(&p,&w,&l)==false);
    w.wind[0]=15.;
    p.body.v[0]=15.;
    assert(f11_loads(&p,&w,&l)&&l.pressure==0.&&l.lift==0.);
}
static void dynamics(void)
{
    F11World w;
    F11Plant p;
    f11_defaults(&w);
    assert(f11_reset(&p,&w));
    F11Actuators c=p.actual;
    c.tilt[1]=c.tilt[0]=F11_HALF_PI;
    c.surface[2]=.5;
    w.jammed=1;
    w.failed=4;
    w.stuck_surface=4;
    assert(f11_integrate(&p,&w,&c,2));
    close_to(p.actual.tilt[1],F11_DT*w.tilt_rate,1.e-12);
    assert(p.actual.tilt[0]==0.&&p.actual.surface[2]==0.);
    close_to(p.actual.thrust[2],c.thrust[2]*exp(-F11_DT/w.thrust_tau),.0001);
    assert(p.actual.thrust[2]>0.);
    F11Plant before=p;
    assert(!f11_integrate(&p,&w,&c,0));
    assert(!f11_integrate(&p,&w,&c,17));
    c.tilt[0]=NAN;
    assert(!f11_integrate(&p,&w,&c,2));
    c.tilt[0]=F11_HALF_PI;
    c.thrust[3]=7000.01;
    assert(!f11_integrate(&p,&w,&c,2));
    assert(!memcmp(&p,&before,sizeof p));
    f11_defaults(&w);
    assert(f11_reset(&p,&w));
    c=p.actual;
    for(unsigned j=0;j<6;j++)c.tilt[j]=.2;
    F11Plant fine=p,coarse=p;
    for(unsigned k=0;k<80;k++){
        assert(f11_integrate(&p,&w,&c,2));
        assert(f11_integrate(&coarse,&w,&c,1));
        assert(f11_integrate(&fine,&w,&c,8));
    }
    close_to(p.body.v[0],fine.body.v[0],1.e-6);
    close_to(coarse.body.p[2],fine.body.p[2],1.e-5);
    assert(fine.body.p[0]>0.);
}
static void allocation(void)
{
    F11Problem p={.target={24000.,0.,0.,0.}};
    for(unsigned j=0;j<6;j++){
        p.b[0][j]=1.;p.hi[j]=7000.;p.preference[j]=4000.;
    }
    double u[10],res[4];
    unsigned count=0;
    assert(f11_allocate(&p,u,res,&count)&&count==1);
    for(unsigned i=0;i<6;i++)close_to(u[i],4000.,1.e-9);
    p.hi[0]=0.;
    assert(f11_allocate(&p,u,res,&count)&&u[0]==0.);
    assert(res[0]>0.&&res[0]<1.);
    p.target[0]=60000.;
    assert(f11_allocate(&p,u,res,&count)&&count<=64);
    close_to(res[0],25000.,1.e-7);
    p.target[0]=INFINITY;
    count=0;
    assert(!f11_allocate(&p,u,res,&count)&&!count&&res[0]>24999.);
    p.target[0]=0.;
    p.lo[2]=7001.;
    assert(!f11_allocate(&p,u,res,&count));
}
static void collective(void)
{
    const double x[6]={.7,.7,-1.4,.7,.7,-1.4},y[6]={-4.,-1.7,-1.1,4.,1.7,1.1};
    F11Problem p={0};
    double lo=-1.,hi=-1.;
    for(unsigned j=0;j<6;j++){
        p.b[0][j]=1.;p.b[1][j]=-y[j];p.b[2][j]=x[j];p.b[3][j]=j%2?-.08:.08;
        p.hi[j]=7000.;
    }
    assert(!f11_collective(&p,&lo,&hi)&&lo==-1.&&hi==-1.);
    for(unsigned j=0;j<6;j++){
        F11Hover h;
        p.hi[j]=0.;
        assert(f11_collective(&p,&lo,&hi));
        assert(f11_hover(2400.,0.,0.,1u<<j,7000.,&h));
        close_to(lo,0.,1.e-8);
        close_to(hi,7000.*2400.*F11_G/h.cap_required,1.e-6);
        p.hi[j]=7000.;
    }
    p.hi[0]=0.;
    assert(!f11_collective(&p,&lo,&lo));
    p.target[2]=100000.;
    assert(!f11_collective(&p,&lo,&hi));
    p.target[2]=NAN;
    assert(!f11_collective(&p,&lo,&hi));
    p.target[2]=0.;p.lo[8]=.1;
    assert(!f11_collective(&p,&lo,&hi));
    p.lo[8]=0.;p.b[2][5]=INFINITY;
    assert(!f11_collective(&p,&lo,&hi));
}
static void checks(void)
{
    F11Sense m={.mass=2400.,.density=1.225};
    m.nav.q[0]=1.;
    F11Target t={0};
    F11Law law={0};
    F11Action a;
    assert(f11_control(&law,&m,&t,&a)&&f11_recheck(&m,&a));
    close_to(a.force_goal,2400.*F11_G,1.e-8);
    assert(law.steps==1);
    /* A zero pressure code and the adjacent positive code must both
     * permit pitch braking at low groundspeed. */
    F11Law low[2]={{0}};
    F11Action braking[2];
    F11Sense near=m;
    near.nav.v[0]=1.;
    for(unsigned j=0;j<2;j++){
        near.speed=j?1.31059:0.;
        for(unsigned i=0;i<100;i++)assert(f11_control(low+j,&near,&t,braking+j));
        assert(braking[j].pitch_ref>.05);
    }
    close_to(braking[0].pitch_ref,braking[1].pitch_ref,.001);
    F11Action changed=a;
    changed.command.thrust[5]+=1.;
    assert(!f11_recheck(&m,&changed));
    changed=a;
    changed.command.tilt[3]=.1;
    assert(!f11_recheck(&m,&changed));
    changed=a;
    changed.residual[0]=NAN;
    assert(!f11_recheck(&m,&changed));
    m.nav.v[0]=m.speed=62.;
    t.speed=62.;
    m.wing_fraction=.98;
    assert(f11_control(&law,&m,&t,&a)&&f11_recheck(&m,&a));
    a.command.surface[2]+=.01;
    assert(!f11_recheck(&m,&a));
    F11Law before=law;
    m.nav.q[1]=1.;
    assert(!f11_control(&law,&m,&t,&a));
    assert(!memcmp(&law,&before,sizeof law));
}
int main(void)
{
    static_capability();
    collective();
    forces();
    dynamics();
    allocation();
    checks();
    puts("PASS six-station force signs, RK4, trim bounds, QR and recheck.");
    return 0;
}
