#include "observe10.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(c) do { if(!(c)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#c); return 1; } } while(0)

typedef struct { double p[3],v[3],q[4],w[3]; } Estimate10;
static bool run(O10State *s,unsigned k,const O10Truth *t,unsigned fault,Estimate10 *e)
{
    return o10_step(s,k,t,fault,e->p,e->v,e->q,e->w);
}

/* Analytic translation, Euler rates and DCM, independent of the synthetic
   magnetic encoder's quaternion implementation. */
static O10Truth path(double t,bool moving)
{
    O10Truth z={.q={1,0,0,0},.specific_force={0,0,-9.80665}};
    if(!moving) return z;
    const double freq[3]={0.7,0.9,0.96},amplitude[3]={1.0,0.6,0.08};
    double a[3];
    for(unsigned j=0;j<3u;j++) {
        double u=t*freq[j];
        z.p[j]=amplitude[j]*(1.0-cos(u));
        z.v[j]=amplitude[j]*freq[j]*sin(u);
        a[j]=amplitude[j]*freq[j]*freq[j]*cos(u);
    }
    a[2]-=9.80665;
    double r=.14*sin(.8*t),p=.07*sin(.45*t),y=.32*sin(.67*t);
    double rd=.14*.8*cos(.8*t),pd=.07*.45*cos(.45*t),yd=.32*.67*cos(.67*t);
    double sr=sin(r),cr=cos(r),sp=sin(p),cp=cos(p),sy=sin(y),cy=cos(y);
    z.omega[0]=rd-yd*sp;
    z.omega[1]=pd*cr+yd*cp*sr;
    z.omega[2]=-pd*sr+yd*cp*cr;
    double f=cy*a[0]+sy*a[1],l=-sy*a[0]+cy*a[1];
    z.specific_force[0]=cp*f-sp*a[2];
    z.specific_force[1]=sr*(sp*f+cp*a[2])+cr*l;
    z.specific_force[2]=cr*(sp*f+cp*a[2])-sr*l;
    sr=sin(r/2);cr=cos(r/2);sp=sin(p/2);cp=cos(p/2);sy=sin(y/2);cy=cos(y/2);
    z.q[0]=cr*cp*cy+sr*sp*sy;
    z.q[1]=sr*cp*cy-cr*sp*sy;
    z.q[2]=cr*sp*cy+sr*cp*sy;
    z.q[3]=cr*cp*sy-sr*sp*cy;
    return z;
}
static double distance(const double *a,const double *b)
{
    return hypot(hypot(a[0]-b[0],a[1]-b[1]),a[2]-b[2]);
}
static int tracking(unsigned scenario)
{
    O10State s[3];
    Estimate10 out[3];
    double peak[4]={},tail[4]={};
    for(unsigned j=0;j<3u;j++) o10_reset(s+j,j);
    for(unsigned k=0;k<2400u;k++) {
        O10Truth t=path(.005*k,scenario!=0u);
        unsigned fault=scenario==2u && k>=400u && k<1000u?O10_GNSS_GAP:O10_NORMAL;
        for(unsigned j=0;j<3u;j++) {
            O10State *a=s+j;
            Estimate10 *e=out+j;
            CHECK(run(a,k,&t,fault,e));
            double d=0;
            for(unsigned i=0;i<4u;i++) d+=t.q[i]*e->q[i];
            double err[4]={distance(e->p,t.p),distance(e->v,t.v),
                2*acos(fmin(fabs(d),1.0))*57.295779513,distance(e->w,t.omega)};
            for(unsigned i=0;i<4u;i++) {
                CHECK(isfinite(err[i]));
                peak[i]=fmax(peak[i],err[i]);
                if(k>=2000u) tail[i]=fmax(tail[i],err[i]);
            }
            if(fault && k==999u) CHECK(a->degraded&OBS_GPS);
            for(unsigned i=0;i<OT_NAV_DIM;i++) {
                CHECK(a->nav.cov[i][i]>0.0f);
                for(unsigned l=0;l<i;l++)
                    CHECK(fabs(a->nav.cov[i][l]-a->nav.cov[l][i])<1e-6);
            }
        }
        if(!k) CHECK(memcmp(&out[0],&out[1],sizeof out[0])!=0);
    }
    printf("scenario=%u peak[m m/s deg rad/s] %.7f %.7f %.7f %.7f"
           " last2s %.7f %.7f %.7f %.7f\n",scenario,peak[0],peak[1],peak[2],peak[3],
           tail[0],tail[1],tail[2],tail[3]);
    CHECK(peak[0]<.25 && peak[1]<.13 && peak[2]<1.0 && peak[3]<.003);
    CHECK(tail[0]<.05 && tail[1]<.04 && tail[2]<.45);
    for(unsigned j=0;j<3u;j++) {
        CHECK(s[j].samples[O10_IMU]==2400u && s[j].samples[O10_DP]==600u);
        CHECK(s[j].nav.accepted[0]==600u && s[j].nav.accepted[1]==480u);
        CHECK(s[j].nav.accepted[2]==(scenario==2u?90u:120u));
        CHECK(s[j].age_us[0]==15000u && s[j].degraded==0u);
        CHECK(s[j].nav.seen[0]==s[j].now-15000u);
    }
    return 0;
}
static int faults(void)
{
    O10State s;
    O10Truth t=path(0,false);
    Estimate10 out={};
    o10_reset(&s,3);
    CHECK(!run(&s,0,&t,0,&out));
    for(unsigned skip=0;skip<4u;skip++) {
        o10_reset(&s,0);
        for(unsigned k=0;k<40u;k++) {
            Estimate10 prior=out;
            if(k==8u+skip) {
                CHECK(!run(&s,k,&t,O10_IMU_IO,&out));
                CHECK(!s.available && !s.latched && s.status[O10_IMU]==S_IO);
                CHECK(memcmp(&prior,&out,sizeof out)==0);
            } else CHECK(run(&s,k,&t,0,&out));
        }
        CHECK(s.errors[O10_IMU]==1u && s.samples[O10_IMU]==39u);
    }
    o10_reset(&s,1);
    CHECK(!run(&s,0,&t,O10_IMU_IO,&out));
    CHECK(!run(&s,1,&t,O10_IMU_IO,&out) && s.latched);
    CHECK(!run(&s,2,&t,0,&out));
    o10_reset(&s,0);
    for(unsigned k=0;k<61u;k++) {
        unsigned fault=(k==20u)?O10_GNSS_CRC:(k==24u)?O10_BARO_BAD:
                       (k==30u)?O10_MAG_OVERRUN:(k==32u)?O10_DP_STALE:O10_NORMAL;
        CHECK(run(&s,k,&t,fault,&out));
        if(k==20u) CHECK(s.status[O10_GNSS]==S_CHECKSUM && s.nav.accepted[2]==1u);
        if(k==27u) CHECK(s.status[O10_BARO]==S_BAD && s.nav.accepted[0]==6u);
        if(k==30u) CHECK(s.status[O10_MAG]==S_OVERRUN && s.nav.accepted[1]==6u);
        if(k==32u) CHECK(s.status[O10_DP]==S_STALE);
    }
    CHECK(s.ubx.bad==1u && s.ubx.good==3u && s.degraded==0u);
    o10_reset(&s,2);
    CHECK(run(&s,0,&t,0,&out));
    for(unsigned k=1;k<720u;k++)
        CHECK(run(&s,k,&t,O10_GNSS_GAP,&out)==(k<=700u));
    CHECK(s.reason==O10_EXPIRED && !s.available && !s.latched);
    CHECK(run(&s,720,&t,0,&out) && s.age_us[2]==0u);
    CHECK(!run(&s,720,&t,0,&out) && s.reason==O10_ORDER && s.latched);
    o10_reset(&s,0);
    CHECK(!run(&s,1,&t,0,&out) && s.reason==O10_ORDER);
    o10_reset(&s,0);
    s.cal.axis[0]=-1;
    CHECK(!run(&s,0,&t,0,&out) && s.status[O10_IMU]==S_CONFIG);
    o10_reset(&s,0);
    t.specific_force[0]=55;
    CHECK(!run(&s,0,&t,0,&out) && s.status[O10_IMU]==S_CLIP);
    o10_reset(&s,0);
    t=path(0,false); t.q[0]=NAN;
    CHECK(!run(&s,0,&t,0,&out) && s.reason==O10_INPUT);
    o10_reset(&s,0);
    t=path(0,false); t.v[0]=20;
    CHECK(run(&s,0,&t,0,&out) && fabs(s.airspeed_m_s-20)<0.1);
    CHECK(s.nav.rejected[2]==1u && s.nav.accepted[2]==0u);
    /* Advance the test fixture to just before uint32_t usec wrap. */
    o10_reset(&s,0);
    t=path(0,false);
    for(unsigned k=0;k<20u;k++) CHECK(run(&s,k,&t,0,&out));
    s.next=858980u;
    s.nav.now=s.next*5000u-5000u;
    for(unsigned j=0;j<3u;j++) s.nav.seen[j]=s.nav.now-s.age_us[j];
    for(unsigned k=858980u;k<859020u;k++) CHECK(run(&s,k,&t,0,&out));
    CHECK(s.nav.accepted[0]==15u && s.nav.accepted[1]==12u && s.nav.accepted[2]==3u);
    CHECK(s.age_us[0]==15000u && s.age_us[2]==95000u);
    s.age_us[2]=UINT32_MAX-100u;
    CHECK(!run(&s,859020u,&t,O10_GNSS_GAP,&out));
    CHECK(s.age_us[2]==UINT32_MAX && s.reason==O10_EXPIRED);
    return 0;
}
int main(void)
{
    for(unsigned j=0;j<3u;j++) CHECK(tracking(j)==0);
    CHECK(faults()==0);
    printf("fault checks passed, bytes per lane=%zu\n",sizeof(O10State));
    return 0;
}
