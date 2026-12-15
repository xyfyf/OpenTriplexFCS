/* SPDX-License-Identifier: GPL-3.0-or-later
 * Rigid-body near-hover SIL plant. SI, NED and body FRD. The only sink for
 * virtual endpoint output. No aerodynamic surfaces, ground or contact model. */
#include "triplex10.h"
#include <math.h>
#include <string.h>

static const double g=9.80665;
static const double mass=2400.0;
enum { N=19 }; /* p, v, body-to-NED quaternion, rates, six thrust states */
static void derivative(const double z[N],const double cmd[6],unsigned failed,
                       const double external[3], double dz[N])
{
    const double w=z[6],x=z[7],y=z[8],h=z[9],p=z[10],q=z[11],r=z[12];
    const double *t=z+13;
    double force=0;
    for(unsigned i=0;i<6;i++){
        force+=t[i];
        double demand=(failed&(1u<<i))?0:cmd[i];
        dz[13+i]=(demand-t[i])/.045;
    }
    for(unsigned i=0;i<3;i++) dz[i]=z[3+i];
    dz[3]=-force/mass*2*(x*h+w*y);
    dz[4]=-force/mass*2*(y*h-w*x);
    dz[5]=g-force/mass*(1-2*(x*x+y*y));
    dz[6]=-.5*(x*p+y*q+h*r);
    dz[7]= .5*(w*p+y*r-h*q);
    dz[8]= .5*(w*q+h*p-x*r);
    dz[9]= .5*(w*r+x*q-y*p);
    const double L=4*(t[0]-t[3])+1.7*(t[1]-t[4])+1.1*(t[2]-t[5]);
    const double M=.7*(t[0]+t[1]+t[3]+t[4])-1.4*(t[2]+t[5]);
    const double Y=.08*(t[0]-t[1]+t[2]-t[3]+t[4]-t[5]);
    dz[10]=(L+external[0]+(6200.-8700.)*q*r)/4800.;
    dz[11]=(M+external[1]+(8700.-4800.)*r*p)/6200.;
    dz[12]=(Y+external[2]+(4800.-6200.)*p*q)/8700.;
}
void t10_plant_reset(T10Plant *s)
{
    if(!s)return;
    *s=(T10Plant){0};
    s->body.q[0]=1;
    s->body.specific_force[2]=-g;
    for(unsigned i=0;i<6;i++) s->thrust[i]=mass*g/6.;
}
bool t10_plant_step(T10Plant *s,const double cmd[6],unsigned failed,const double ext[3])
{
    if(!s||!cmd||!ext||failed>63u)return false;
    for(unsigned i=0;i<6;i++)if(!inside8(cmd[i],0,10000.))return false;
    for(unsigned i=0;i<3;i++)if(!inside8(ext[i],-10000.,10000.))return false;
    double z[N],a[N],b[N],c[N],d[N],scratch[N];
    memcpy(z,s->body.p,sizeof s->body.p);
    memcpy(z+3,s->body.v,sizeof s->body.v);
    memcpy(z+6,s->body.q,sizeof s->body.q);
    memcpy(z+10,s->body.omega,sizeof s->body.omega);
    memcpy(z+13,s->thrust,sizeof s->thrust);
    const double dt=.0025;
    for(unsigned sub=0;sub<2;sub++){
        derivative(z,cmd,failed,ext,a);
        for(unsigned i=0;i<N;i++)scratch[i]=z[i]+dt*.5*a[i];
        derivative(scratch,cmd,failed,ext,b);
        for(unsigned i=0;i<N;i++)scratch[i]=z[i]+dt*.5*b[i];
        derivative(scratch,cmd,failed,ext,c);
        for(unsigned i=0;i<N;i++)scratch[i]=z[i]+dt*c[i];
        derivative(scratch,cmd,failed,ext,d);
        for(unsigned i=0;i<N;i++){
            z[i]+=dt*(a[i]+2*b[i]+2*c[i]+d[i])/6;
            if(!isfinite(z[i]))return false;
        }
        double n=sqrt(z[6]*z[6]+z[7]*z[7]+z[8]*z[8]+z[9]*z[9]);
        if(!inside8(n,.999,1.001))return false;
        for(unsigned i=6;i<10;i++)z[i]/=n;
    }
    memcpy(s->body.p,z,sizeof s->body.p);
    memcpy(s->body.v,z+3,sizeof s->body.v);
    memcpy(s->body.q,z+6,sizeof s->body.q);
    memcpy(s->body.omega,z+10,sizeof s->body.omega);
    memcpy(s->thrust,z+13,sizeof s->thrust);
    double sum=0;
    for(unsigned i=0;i<6;i++)sum+=s->thrust[i];
    s->body.specific_force[0]=s->body.specific_force[1]=0;
    s->body.specific_force[2]=-sum/mass;
    return true;
}
