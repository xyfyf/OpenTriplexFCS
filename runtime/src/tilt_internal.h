/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef TILT_INTERNAL_H
#define TILT_INTERNAL_H
#include "tilt11.h"
#include <math.h>
#include "replay_math11.h"

enum { F11_FRAME_US = 1000000 / F11_HZ };
#if defined(OT_RATE_PID) && OT_RATE_PID
bool f11_constrain(const F11Sense *sense,const F11Flight *flight,F11Problem *p);
#include "FlightChecks.hpp"
bool f11_allocate_scheduled(const F11Problem *p, double priority, double *solution,
                            double *residual, unsigned *iterations);
void f11_reacquire(F11Law *s,unsigned intent,uint32_t frame);
bool f11_same_authority(const F11Action *a,const F11Action *b,bool reentry);
bool f11_same_transfer(const F11Action *a,const F11Action *b);
unsigned f11_slew_mask(const F11Sense *sense,const F11Flight *flight,const F11Actuators *a);
#else
/* The historical baseline never receives a managed-flight request. */
typedef struct F11Flight F11Flight;
#endif
/* Internal, transactional RK4 over a nonempty part of one plant frame. */
bool f11_integrate_us(F11Plant *p, const F11World *w, const F11Actuators *cmd,
                      unsigned duration_us, unsigned substeps);

/* Private SIL input for redistributing an externally requested wrench with
 * vertical axes. The caller supplies no plant state or solver coefficients.
 * A zero step limit disables the optional bound around the last publication. */
typedef struct {
    double demand[4], divisor[4], previous[F11_STATIONS], step;
} F11Effort;
bool f11_control_effort(F11Law *state, const F11Sense *sense, const F11Target *target,
                        const F11Effort *effort, F11Action *out);

static const double station_x[]={.7,.7,-1.4,.7,.7,-1.4};
static const double station_y[]={-4.,-1.7,-1.1,4.,1.7,1.1};
static const double reaction[]={.08,-.08,.08,-.08,.08,-.08};
static const double inertia[]={4800.,6200.,8700.};
static inline double bound(double v,double a,double b){return v<a?a:v>b?b:v;}
static inline bool valid(double v,double a,double b){return isfinite(v)&&v>=a&&v<=b;}
static inline double smooth(double v,double a,double b)
{
    double x=bound((v-a)/(b-a),0.,1.);
    return x*x*(3.-2.*x);
}
static inline double along11(const double v[3],double course)
{
    return v[0]*rm11_cos(course)+v[1]*rm11_sin(course);
}
static inline double across11(const double v[3],double course)
{
    return v[1]*rm11_cos(course)-v[0]*rm11_sin(course);
}
static inline double xt11(const double p[3],double north,double east,double course)
{
    return (p[1]-east)*rm11_cos(course)-(p[0]-north)*rm11_sin(course);
}
static inline void rotate11(const double q[4],const double x[3],bool inverse,double y[3])
{
    double a=inverse?-q[0]:q[0];
    double i=2.*(q[2]*x[2]-q[3]*x[1]);
    double j=2.*(q[3]*x[0]-q[1]*x[2]);
    double k=2.*(q[1]*x[1]-q[2]*x[0]);
    y[0]=x[0]+a*i+q[2]*k-q[3]*j;
    y[1]=x[1]+a*j+q[3]*i-q[1]*k;
    y[2]=x[2]+a*k+q[1]*j-q[2]*i;
}
static inline void euler11(const double q[4],double rpy[3])
{
    rpy[0]=rm11_atan2(2.*(q[0]*q[1]+q[2]*q[3]),1.-2.*(q[1]*q[1]+q[2]*q[2]));
    rpy[1]=rm11_asin(bound(2.*(q[0]*q[2]-q[3]*q[1]),-1.,1.));
    rpy[2]=rm11_atan2(2.*(q[0]*q[3]+q[1]*q[2]),1.-2.*(q[2]*q[2]+q[3]*q[3]));
}
#endif
