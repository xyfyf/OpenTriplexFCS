/* Host-only tests. No board, timing source, driver or actuator access. */
#include "control10.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REQUIRE(x) do { if (!(x)) { \
    fprintf(stderr, "control10:%d: %s\n", __LINE__, #x); exit(EXIT_FAILURE); \
} } while (0)

static const double dt = .005;
static const double mg = 2400. * 9.80665;
static const double pi = 3.14159265358979323846;
static const C10Estimate level = {.q = {1.,0.,0.,0.}};
static const C10Target origin = {{0.,0.,0.},0.};

static void check_change(const double prev[4], const double d[4])
{
    const double step[4] = {100., 650., 650., 40.};
    for (unsigned i = 0; i < 4u; ++i)
        REQUIRE(isfinite(d[i]) && fabs(d[i]-prev[i]) <= step[i]+1.e-9);
    REQUIRE(d[0]>=20000. && d[0]<=30000.);
    REQUIRE(fabs(d[1])<=10000. && fabs(d[2])<=10000. && fabs(d[3])<=720.);
}

/* Compare the caller's previous state and a canary output byte for byte. */
static void reject(C10State *s, const C10Estimate *e, const C10Target *t)
{
    unsigned char before[sizeof(C10State)];
    double d[4] = {-1.,7.,2.,100.}, saved[4];
    if (s) memcpy(before, s, sizeof before);
    memcpy(saved, d, sizeof d);
    REQUIRE(!c10_step(s,e,t,false,d));
    if (s) REQUIRE(!memcmp(before,s,sizeof before));
    REQUIRE(!memcmp(saved,d,sizeof d));
}

static void invalid_inputs(void)
{
    C10State c = {0};
    c10_reset(NULL);
    reject(&c,&level,&origin);
    c10_reset(&c);
    double d[4];
    REQUIRE(c10_step(&c,&level,&origin,false,d));
    reject(NULL,&level,&origin);
    reject(&c,NULL,&origin);
    reject(&c,&level,NULL);
    C10State saved = c;
    REQUIRE(!c10_step(&c,&level,&origin,false,NULL));
    REQUIRE(!memcmp(&c,&saved,sizeof c));
    for (unsigned i=0; i<3u; ++i) {
        C10Estimate e = level;
        C10Target t = origin;
        e.p[i] = NAN; reject(&c,&e,&origin);
        e = level; e.v[i] = INFINITY; reject(&c,&e,&origin);
        e = level; e.omega[i] = -2.01; reject(&c,&e,&origin);
        t.p[i] = -5.00001; reject(&c,&level,&t);
        t.p[i] = NAN; reject(&c,&level,&t);
    }
    for (unsigned i=0; i<4u; ++i) {
        C10Estimate e = level;
        e.q[i] = DBL_MAX; reject(&c,&e,&origin);
        e.q[i] = NAN; reject(&c,&e,&origin);
        C10State broken = c;
        broken.previous[i] = NAN; reject(&broken,&level,&origin);
    }
    C10Target t = origin;
    t.yaw = 7.; reject(&c,&level,&t);
    t.yaw = NAN; reject(&c,&level,&t);
    C10Estimate e = level;
    e.q[0]=0.; reject(&c,&e,&origin);
    e.q[0]=.98; reject(&c,&e,&origin);
    e.q[0]=cos(.23); e.q[1]=sin(.23); reject(&c,&e,&origin);
    e=level; e.p[0]=9.; e.p[1]=9.; reject(&c,&e,&origin);
    e=level; e.v[0]=4.; e.v[1]=4.; reject(&c,&e,&origin);
    e=level; e.v[2]=-4.001; reject(&c,&e,&origin);
    e=level; e.p[2]=8.01; reject(&c,&e,&origin);
    c.integral[1]=.29; reject(&c,&level,&origin);
    c=saved; c.heading=NAN; reject(&c,&level,&origin);
    c=saved; c.started=3u; reject(&c,&level,&origin);
}

static void signs_and_limits(void)
{
    C10State c;
    c10_reset(&c);
    double d[4];
    REQUIRE(c10_step(&c,&level,&origin,false,d));
    REQUIRE(fabs(d[0]-mg)<1.e-8 && d[1]==0. && d[2]==0. && d[3]==0.);
    C10Target t = {{1.,1.,-.5},.3};
    REQUIRE(c10_step(&c,&level,&t,false,d));
    REQUIRE(d[0]>mg && d[1]>0. && d[2]<0. && d[3]>0.);
    REQUIRE(fabs(c.heading-.0011)<1.e-12);
    C10Estimate spin = level;
    spin.omega[0]=1.8; spin.omega[1]=-1.8; spin.omega[2]=1.9;
    c10_reset(&c);
    for (unsigned k=0; k<180u; ++k) {
        C10State prev=c;
        if (k==90u) {
            for (unsigned j=0; j<3u; ++j) spin.omega[j] *= -1.;
            t.p[2]=.5;
        }
        REQUIRE(c10_step(&c,&spin,&t,false,d));
        check_change(prev.previous,d);
        REQUIRE(c.integral[2]==0.); /* local slew or magnitude clipping */
        if (k==89u) REQUIRE(d[1]==-10000. && d[2]==10000. && d[3]==-720.);
    }
    REQUIRE(d[0]<mg && d[1]==10000. && d[2]==-10000. && d[3]==720.);
    t=(C10Target){{.25,-.25,-.2},0.};
    c10_reset(&c);
    for (unsigned k=0; k<2000u; ++k) REQUIRE(c10_step(&c,&level,&t,true,d));
    for (unsigned i=0; i<3u; ++i) REQUIRE(c.integral[i]==0.);
    for (unsigned k=0; k<5000u; ++k) REQUIRE(c10_step(&c,&level,&t,false,d));
    REQUIRE(c.integral[0]==.28 && c.integral[1]==-.28 && c.integral[2]==-.40);
    C10State prev=c;
    for (unsigned i=0; i<3u; ++i) t.p[i]*=-1.;
    for (unsigned k=0; k<200u; ++k) REQUIRE(c10_step(&c,&level,&t,false,d));
    for (unsigned i=0; i<3u; ++i) REQUIRE(fabs(c.integral[i])<fabs(prev.integral[i]));
    c10_reset(&c);
    t=(C10Target){{5.,5.,5.},0.};
    for (unsigned k=0; k<500u; ++k) REQUIRE(c10_step(&c,&level,&t,false,d));
    for (unsigned i=0; i<3u; ++i) REQUIRE(c.integral[i]==0.);
}

static void heading_and_sign(void)
{
    for (int h=-1; h<=1; h+=2) {
        double yaw=(double)h*(pi-.02);
        C10Estimate e=level;
        e.q[0]=cos(.5*yaw); e.q[3]=sin(.5*yaw);
        C10Estimate opposite=e;
        for (unsigned i=0; i<4u; ++i) opposite.q[i]*=-1.;
        C10Target t={{0.,0.,0.},-yaw};
        C10State a,b;
        c10_reset(&a); c10_reset(&b);
        for (unsigned k=0;k<80u;++k) {
            double x[4],y[4];
            REQUIRE(c10_step(&a,&e,&t,false,x));
            REQUIRE(c10_step(&b,&opposite,&t,false,y));
            for (unsigned i=0; i<4u; ++i) REQUIRE(fabs(x[i]-y[i])<1.e-9);
            REQUIRE(x[3]*(double)h>0.);
        }
        REQUIRE(fabs(a.heading-t.yaw)<1.e-12);
    }
}

/* Independent synthetic fixture. One sampled command delay, 45 ms first-
 * order wrench response, Newton-Euler dynamics, normalized quaternion.
 * Deliberately excludes allocation, sensors, aerodynamics and contact. */
static void advance(C10Estimate *x, double f[4], const double cmd[4],
                    double roll_pulse, double bias)
{
    for (unsigned j=0; j<4u; ++j)
        f[j] += (1.-exp(-dt/.045))*(cmd[j]-f[j]);
    double w=x->q[0], i=x->q[1], j=x->q[2], k=x->q[3];
    double a[3]={-2.*(i*k+w*j)*f[0]/2400.+bias,
                 -2.*(j*k-w*i)*f[0]/2400.,
                 9.80665-(1.-2.*(i*i+j*j))*f[0]/2400.};
    for (unsigned n=0; n<3u; ++n) {
        x->p[n]+=dt*(x->v[n]+.5*dt*a[n]);
        x->v[n]+=dt*a[n];
    }
    double p=x->omega[0], q=x->omega[1], r=x->omega[2];
    x->omega[0]+=dt*(f[1]+roll_pulse-2500.*q*r)/4800.;
    x->omega[1]+=dt*(f[2]+3900.*p*r)/6200.;
    x->omega[2]+=dt*(f[3]-1400.*p*q)/8700.;
    x->q[0]-=.5*dt*(i*p+j*q+k*r);
    x->q[1]+=.5*dt*(w*p+j*r-k*q);
    x->q[2]+=.5*dt*(w*q+k*p-i*r);
    x->q[3]+=.5*dt*(w*r+i*q-j*p);
    double n=hypot(hypot(x->q[0],x->q[1]),hypot(x->q[2],x->q[3]));
    for (unsigned m=0; m<4u; ++m) x->q[m]/=n;
}

static void follow(C10Target t, double initial_yaw, double impulse, double bias,
                   unsigned frames)
{
    C10State c;
    c10_reset(&c);
    C10Estimate e=level;
    e.q[0]=cos(initial_yaw*.5); e.q[3]=sin(initial_yaw*.5);
    double actual[4]={mg,0.,0.,0.}, last[4]={mg,0.,0.,0.};
    double max_roll_rate=0.;
    for (unsigned k=0; k<frames; ++k) {
        double d[4];
        REQUIRE(c10_step(&c,&e,&t,false,d));
        check_change(last,d);
        advance(&e,actual,last,k>=500u && k<545u ? impulse : 0.,bias);
        memcpy(last,d,sizeof last);
        if (k>=500u && k<545u) max_roll_rate=fmax(max_roll_rate,fabs(e.omega[0]));
    }
    double yaw=atan2(2.*(e.q[0]*e.q[3]+e.q[1]*e.q[2]),
                     1.-2.*(e.q[2]*e.q[2]+e.q[3]*e.q[3]));
    double psi=fabs(remainder(yaw-t.yaw,2.*pi));
    double pe=0.,ve=0.;
    for (unsigned n=0; n<3u; ++n) {
        pe=hypot(pe,e.p[n]-t.p[n]);
        ve=hypot(ve,e.v[n]);
    }
    printf("control10 %u frames: position %.6f m, speed %.6f m/s, heading %.6f rad\n",
           frames,pe,ve,psi);
    REQUIRE(pe<.035 && ve<.008 && psi<.005);
    if (impulse!=0.) REQUIRE(max_roll_rate>.006);
    if (bias!=0.) REQUIRE(fabs(c.integral[0]+bias)<.02);
}

int main(void)
{
    invalid_inputs();
    signs_and_limits();
    heading_and_sign();
    follow((C10Target){{2.,-1.,-.65},.33},0.,0.,0.,4000u);
    follow((C10Target){{5.,-5.,-5.},pi},0.,900.,0.,6000u);
    follow((C10Target){{-2.,1.,2.},-3.05},3.05,2000.,0.,4000u);
    follow(origin,0.,2000.,.14,7000u);
    puts("control10: all offline checks passed");
    return 0;
}
