#include "backup10.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#define CHECK(c) do { if(!(c)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#c); return 1; } } while(0)

/* Independent host fixture for near-hover feedback. It tracks a rigid body
   with first-order wrench lag. There is no rotor allocation in this test. */
typedef struct {
    double x[3],v[3],angle[3],rate[3],applied[4];
} Fixture;

static O10Truth measurement_input(const Fixture *f)
{
    double cr=cos(.5*f->angle[0]),sr=sin(.5*f->angle[0]);
    double cp=cos(.5*f->angle[1]),sp=sin(.5*f->angle[1]);
    double cy=cos(.5*f->angle[2]),sy=sin(.5*f->angle[2]);
    O10Truth t={.q={cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,
                   cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy}};
    for(unsigned j=0;j<3u;j++) {
        t.p[j]=f->x[j]; t.v[j]=f->v[j]; t.omega[j]=f->rate[j];
    }
    t.specific_force[2]=-f->applied[0]/2400.;
    return t;
}

static void advance(Fixture *f,const double d[4],unsigned k)
{
    const double dt=.005;
    for(unsigned i=0;i<4u;i++) f->applied[i]+=(1.-exp(-dt/.045))*(d[i]-f->applied[i]);
    double u=f->applied[0]/2400.;
    double cr=cos(f->angle[0]),sr=sin(f->angle[0]);
    double cp=cos(f->angle[1]),sp=sin(f->angle[1]);
    double cy=cos(f->angle[2]),sy=sin(f->angle[2]);
    double accel[3]={-u*(cy*sp*cr+sy*sr),-u*(sy*sp*cr-cy*sr),9.80665-u*cp*cr};
    double p=f->rate[0],q=f->rate[1],r=f->rate[2];
    double dot[3]={(f->applied[1]-2500.*q*r)/4800.,
                   (f->applied[2]+3900.*p*r)/6200.,
                   (f->applied[3]-1400.*p*q)/8700.};
    if(k>=400u && k<430u) {
        accel[1]+=.7; accel[2]+=.9; dot[0]+=.6; dot[1]-=.25;
    }
    double yaw=(sr*q+cr*r)/cp;
    f->angle[0]+=dt*(p+sp*yaw);
    f->angle[1]+=dt*(cr*q-sr*r);
    f->angle[2]+=dt*yaw;
    for(unsigned i=0;i<3u;i++) {
        f->x[i]+=dt*(f->v[i]+.5*dt*accel[i]);
        f->v[i]+=dt*accel[i];
        f->rate[i]+=dt*dot[i];
    }
}
static double norm(const double x[3])
{
    return hypot(hypot(x[0],x[1]),x[2]);
}
static int loop(unsigned selected)
{
    Fixture f={.x={.45,-.32,.27},.v={.06,.03,-.04},
               .angle={.024,-.030,.07},.rate={-.012,.018,-.01},
               .applied={23535.96,0,0,0}};
    B10State b[2];
    b10_reset(b,0); b10_reset(b+1,1);
    double peak[4]={0},tail[3]={0};
    for(unsigned k=0;k<3200u;k++) {
        O10Truth t=measurement_input(&f);
        double d[2][4];
        CHECK(b10_step(b,k,&t,0,d[0]));
        CHECK(b10_step(b+1,k,&t,0,d[1]));
        for(unsigned j=0;j<4u;j++) {
            double delta=fabs(d[0][j]-d[1][j]);
            CHECK(delta<100.);
            peak[j]=fmax(peak[j],delta);
        }
        if(k>=2800u) {
            tail[0]=fmax(tail[0],norm(f.x));
            tail[1]=fmax(tail[1],norm(f.v));
            tail[2]=fmax(tail[2],norm(f.angle));
        }
        advance(&f,d[selected],k);
    }
    printf("B%u peak differences [N N.m N.m N.m] %.6f %.6f %.6f %.6f"
           " final 2s peaks [m m/s rad] %.7f %.7f %.7f\n",selected+1u,
           peak[0],peak[1],peak[2],peak[3],tail[0],tail[1],tail[2]);
    for(unsigned j=0;j<4u;j++) CHECK(peak[j]>0.);
    CHECK(tail[0]<.04 && tail[1]<.04 && tail[2]<.005);
    return 0;
}
static int reject(void)
{
    Fixture f={.applied={23535.96}};
    O10Truth t=measurement_input(&f);
    B10State s;
    double d[4]={0},old[4]={0};
    b10_reset(&s,0);
    CHECK(b10_step(&s,0,&t,0,d));
    memcpy(old,d,sizeof old);
    CHECK(!b10_step(&s,1,&t,1,d) && s.failed && !s.ready);
    CHECK(!b10_step(&s,2,&t,0,d) && memcmp(old,d,sizeof old)==0);
    b10_reset(&s,1);
    CHECK(!b10_step(&s,1,&t,0,d));
    b10_reset(&s,2);
    CHECK(!b10_step(&s,0,&t,0,d));
    b10_reset(&s,1);
    CHECK(b10_step(&s,0,&t,0,d));
    t.p[0]=.25;
    CHECK(!b10_step(&s,1,&t,0,d));
    t=measurement_input(&f);
    b10_reset(&s,0);
    t.q[0]=NAN;
    CHECK(!b10_step(&s,0,&t,0,d));
    b10_reset(&s,0);
    t=measurement_input(&f);
    t.omega[1]=2.3;
    CHECK(!b10_step(&s,0,&t,0,d));
    t=measurement_input(&f);
    b10_reset(&s,0);
    CHECK(b10_step(&s,0,&t,0,d));
    s.rate[0]=INFINITY;
    CHECK(!b10_step(&s,1,&t,0,d) && s.failed);
    return 0;
}
int main(void)
{
    CHECK(loop(0)==0);
    CHECK(loop(1)==0);
    CHECK(reject()==0);
    printf("backup fault checks passed, bytes per lane=%zu\n",sizeof(B10State));
    return 0;
}
