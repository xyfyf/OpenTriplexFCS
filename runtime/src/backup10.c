/* Host-only backup experiment. No primary navigation, actuator or bus API. */
#include "backup10.h"
#include <math.h>

#define B10_TAG UINT32_C(0x42313031)
static const double period=.005, gravity=9.80665;

/* Quantized local tracker, reference directions and rate pickoff. */
typedef struct {
    int32_t pos[3], speed[3], gyro[3], direction[5];
    unsigned sequence, type;
} BackupSample;
typedef struct { double p[3],v[3],angle[3],w[3]; } Observation;

static double jitter(uint32_t *seed)
{
    *seed=*seed*1664525u+1013904223u;
    return ((double)(*seed>>8)-8388608.0)/8388608.0;
}
static int32_t encode(double value,double scale,double noise,uint32_t *seed)
{
    return (int32_t)lround((value+noise*jitter(seed))*scale);
}
static bool bounded(double a,double limit)
{
    return isfinite(a) && fabs(a)<=limit;
}
static double clamp(double a,double limit)
{
    if(a>limit) return limit;
    return a< -limit?-limit:a;
}

/* The only place where the synthetic plant enters the observation chain.
   B1 uses NED position and a down/heading sensor. B2 uses an ENU tracker
   and the forward direction plus the vertical components of right/down.
   No primary estimate, covariance, command or previous allocation is read. */
static bool instrument(const O10Truth *t,unsigned frame,unsigned lane,
                       uint32_t *seed,BackupSample *m)
{
    if(!t || lane>1u) return false;
    double n=0;
    for(unsigned j=0;j<4u;j++) n+=t->q[j]*t->q[j];
    if(!(fabs(n-1.0)<.001)) return false;
    for(unsigned j=0;j<3u;j++)
        if(!bounded(t->p[j],25.) || !bounded(t->v[j],12.) ||
           !bounded(t->omega[j],4.) || !bounded(t->specific_force[j],60.)) return false;
    m->type=lane; m->sequence=frame;
    for(unsigned j=0;j<3u;j++) {
        unsigned axis=lane && j<2u?1u-j:j;
        double sign=lane && j==2u?-1.:1.;
        m->pos[j]=encode(sign*t->p[axis],lane?2000.:1000.,.001,seed);
        m->speed[j]=encode(sign*t->v[axis],lane?4000.:5000.,.0007,seed);
        m->gyro[j]=encode(t->omega[j],lane?25000.:20000.,.00008,seed);
    }
    double w=t->q[0],x=t->q[1],y=t->q[2],z=t->q[3];
    if(!lane) {
        /* Body components of down, then north/east components of forward. */
        const double d[5]={2.*(x*z-w*y),2.*(y*z+w*x),1.-2.*(x*x+y*y),
                           1.-2.*(y*y+z*z),2.*(x*y+w*z)};
        for(unsigned j=0;j<5u;j++) m->direction[j]=encode(d[j],40000.,.00004,seed);
    } else {
        /* ENU forward, up projection of right, up projection of down. */
        const double d[5]={2.*(x*y+w*z),w*w+x*x-y*y-z*z,2.*(w*y-x*z),
                           -2.*(w*x+y*z),x*x+y*y-z*z-w*w};
        for(unsigned j=0;j<5u;j++) m->direction[j]=encode(d[j],50000.,.00005,seed);
    }
    return true;
}
static bool decode(const BackupSample *m,const B10State *s,Observation *z)
{
    if(m->sequence!=s->next || m->type!=s->lane) return false;
    double d[5];
    for(unsigned i=0;i<5u;i++) d[i]=m->direction[i]/(m->type?50000.:40000.);
    if(!m->type) {
        if(fabs(hypot(hypot(d[0],d[1]),d[2])-1.)>.003 || d[2]<.90) return false;
        z->angle[0]=atan2(d[1],d[2]);
        z->angle[1]=atan2(-d[0],hypot(d[1],d[2]));
        z->angle[2]=atan2(d[4],d[3]);
    } else {
        if(fabs(hypot(hypot(d[0],d[1]),d[2])-1.)>.003 || d[4]>-.90) return false;
        z->angle[0]=atan2(-d[3],-d[4]);
        z->angle[1]=atan2(d[2],hypot(d[0],d[1]));
        z->angle[2]=atan2(d[0],d[1]);
    }
    for(unsigned j=0;j<3u;j++) {
        unsigned i=m->type && j<2u?1u-j:j;
        double sign=m->type && j==2u?-1.:1.;
        z->p[j]=sign*m->pos[i]/(m->type?2000.:1000.);
        z->v[j]=sign*m->speed[i]/(m->type?4000.:5000.);
        z->w[j]=m->gyro[j]/(m->type?25000.:20000.);
        if(!bounded(z->p[j],j==2u?8.:12.) || !bounded(z->v[j],j==2u?4.:5.) ||
           !bounded(z->w[j],2.) || !bounded(z->angle[j],j==2u?1.2:.45)) return false;
    }
    return true;
}

/* Fixed-gain complementary observer. Rate integration is corrected by the
   tracker each tick. Reject inconsistent position and attitude jumps. */
static bool observe(B10State *s,const BackupSample *sample)
{
    Observation z;
    if(!decode(sample,s,&z)) return false;
    for(unsigned i=0;i<3u;i++) {
        if(!bounded(s->p[i],13.) || !bounded(s->v[i],5.1) ||
           !bounded(s->rpy[i],i==2u?1.3:.50) || !bounded(s->rate[i],2.1))
            return false;
    }
    double sr=sin(s->rpy[0]),cr=cos(s->rpy[0]),cp=cos(s->rpy[1]);
    double yaw_rate=(sr*z.w[1]+cr*z.w[2])/cp;
    double euler_dot[3]={z.w[0]+sin(s->rpy[1])*yaw_rate,
                         cr*z.w[1]-sr*z.w[2],yaw_rate};
    for(unsigned i=0;i<3u;i++) {
        if(!s->ready) {
            s->p[i]=z.p[i]; s->v[i]=z.v[i]; s->rpy[i]=z.angle[i]; s->rate[i]=z.w[i];
        } else {
            double pos=s->p[i]+.5*period*(s->v[i]+z.v[i]);
            double angle=s->rpy[i]+period*euler_dot[i];
            if(!bounded(z.p[i]-pos,.10) || !bounded(z.angle[i]-angle,.045)) return false;
            s->p[i]=pos+.24*(z.p[i]-pos);
            s->v[i]+=.65*(z.v[i]-s->v[i]);
            s->rpy[i]=angle+.30*(z.angle[i]-angle);
            s->rate[i]+=.82*(z.w[i]-s->rate[i]);
        }
    }
    s->ready=true;
    return true;
}

/* Low-order near-hover feedback. No waypoint interface or integrator.
   Moments follow the FRD sign convention. */
static bool demand_for_hover(const B10State *s,double out[4])
{
    double n=-.56*s->p[0]-1.23*s->v[0],e=-.56*s->p[1]-1.23*s->v[1];
    double yaw=s->rpy[2],sn=sin(yaw),cs=cos(yaw);
    double roll=clamp((cs*e-sn*n)/gravity,.065);
    double pitch=clamp(-(cs*n+sn*e)/gravity,.065);
    double vertical=clamp(1.32*s->p[2]+1.95*s->v[2],1.25);
    double tilt=cos(s->rpy[0])*cos(s->rpy[1]);
    if(!(tilt>.90)) return false;
    out[0]=2400.*(gravity+vertical)/tilt;
    out[1]=clamp(4800.*(18.*(roll-s->rpy[0])-7.*s->rate[0]),9500.);
    out[2]=clamp(6200.*(18.*(pitch-s->rpy[1])-7.*s->rate[1]),9500.);
    out[3]=clamp(-8700.*(.55*yaw+1.32*s->rate[2]),700.);
    for(unsigned i=0;i<4u;i++) if(!isfinite(out[i])) return false;
    return out[0]>=20000. && out[0]<=30000.;
}
void b10_reset(B10State *s,unsigned lane)
{
    if(!s) return;
    *s=(B10State){.tag=B10_TAG,.lane=lane,.failed=lane>1u,
        .rng=lane?UINT32_C(0x541ec371):UINT32_C(0x6e514228)};
}
bool b10_step(B10State *s,unsigned frame,const O10Truth *truth,unsigned fault,
              double demand[4])
{
    if(!s) return false;
    BackupSample sample;
    double trial[4];
    B10State next=*s;
    if(!demand || s->tag!=B10_TAG || s->failed || fault || frame!=s->next ||
       !instrument(truth,frame,s->lane,&next.rng,&sample) ||
       !observe(&next,&sample) || !demand_for_hover(&next,trial)) {
        s->failed=true; s->ready=false;
        return false;
    }
    next.next++;
    *s=next;
    for(unsigned i=0;i<4u;i++) demand[i]=trial[i];
    return true;
}
