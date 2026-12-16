/* Host SIL only. No hardware access or actuation. */
#include "observe10.h"
#include <math.h>
#include <string.h>

static const NavOrigin origin = {
    .lat0=300000000, .lon0=1000000000, .alt0_mm=0,
    .cos_lat=0.8660254f, .p0=101325.0f, .field={24.0f,1.0f,39.0f}
};

/* Bus emulation is synchronous. Startup sleeps have no wall-clock effect. */
static bool idle(void *ctx,uint32_t us)
{
    return ctx && us>0u;
}
static bool spi(void *ctx,const uint8_t *tx,uint8_t *rx,size_t n)
{
    O10State *s=ctx;
    if(s->fail_spi || n<2u || n>15u) return false;
    unsigned a=tx[0]&127u;
    if(a+n-1u>sizeof s->icm) return false;
    if(tx[0]&128u) {
        rx[0]=0;
        memcpy(rx+1,s->icm+a,n-1u);
        if(a==0x2du) s->icm[a]=0;
        return true;
    }
    if(n!=2u) return false;
    s->icm[a]=tx[1];
    if(a==0x11u && tx[1]==1u) s->icm[0x2d]=0x10;
    return true;
}
static bool i2c(void *ctx,uint8_t addr,const uint8_t *tx,size_t m,uint8_t *rx,size_t n)
{
    O10State *s=ctx;
    if(s->blocked_i2c==0xffu||s->blocked_i2c==addr)return false;
    if(addr==0x28u) {
        if(m || n!=4u) return false;
        memcpy(rx,s->dp,4);
        return true;
    }
    bool mag=addr==0x1eu;
    if((!mag && addr!=0x76u) || (m!=1u && m!=2u)) return false;
    uint8_t *reg=mag?s->lis:s->bmp_reg;
    unsigned a=mag?(tx[0]&127u):tx[0];
    if(m==2u && !n) { reg[a]=tx[1]; return true; }
    if(m!=1u || !n || n>24u || a+n>(mag?128u:256u)) return false;
    if(mag && n>1u && !(tx[0]&128u)) return false;
    memcpy(rx,reg+a,n);
    if(mag && a==0x28u) s->lis[0x27]=0;
    return true;
}
/* Sense loses the entire segment. The alternate Branch interface
 * uses a different controller for each of the three devices. */
static uint8_t blocked(unsigned fault)
{
    switch(fault){
        case O10_I2C_IO: return 0xffu;
        case O12_BARO_IO: return 0x76u;
        case O12_MAG_IO: return 0x1eu;
        case O12_DP_IO: return 0x28u;
        default: return 0;
    }
}

static SensorBus bus(O10State *s)
{
    SensorBus b={s,spi,i2c,idle};
    return b;
}

static void le16(uint8_t *b,uint16_t v)
{
    b[0]=(uint8_t)v; b[1]=(uint8_t)(v>>8);
}
static void le32(uint8_t *b,uint32_t v)
{
    le16(b,(uint16_t)v);
    le16(b+2,(uint16_t)(v>>16));
}
static void be16(uint8_t *b,double x)
{
    long v=lround(x);
    if(v>32767) v=32767;
    if(v< -32768) v=-32768;
    b[0]=(uint8_t)((uint16_t)v>>8);
    b[1]=(uint8_t)v;
}
static void be20(uint8_t *b,uint32_t v)
{
    b[0]=(uint8_t)(v>>12); b[1]=(uint8_t)(v>>4); b[2]=(uint8_t)(v<<4);
}
static double noise(O10State *s,unsigned id)
{
    uint32_t x=s->rng[id];
    x^=x<<13; x^=x>>17; x^=x<<5;
    s->rng[id]=x;
    return (double)(x>>8)*(1.0/8388608.0)-1.0;
}
static void record(O10State *s,unsigned id,SResult result)
{
    s->status[id]=result;
    if(result==S_WAIT) return;
    uint32_t *count=result==S_OK?&s->samples[id]:&s->errors[id];
    if(*count<UINT32_MAX) ++*count;
}

void o10_reset(O10State *s,unsigned lane)
{
    if(!s) return;
    *s=(O10State){0};
    s->lane=lane;
    s->reason=O10_INPUT;
    if(lane>=3u) return;
    for(unsigned j=0;j<O10_DEVICES;j++) {
        s->rng[j]=0x609f21bau^(0x9e3779b9u*(1u+lane*O10_DEVICES+j));
        s->status[j]=S_WAIT;
    }
    s->icm[0x75]=0x47;
    s->lis[0x0f]=0x3d;
    s->bmp_reg[0xd0]=0x58;
    /* Synthetic trim yields exactly 25 C and a 1/6 Pa pressure LSB. */
    le16(s->bmp_reg+0x88,20000);
    le16(s->bmp_reg+0x8a,16384);
    le16(s->bmp_reg+0x8e,37500);
    cal_identity(&s->cal);
    for(unsigned j=0;j<3u;j++) {
        s->cal.a_bias[j]=0.025f*(float)(j+1u);
        s->cal.w_bias[j]=-0.001f*(float)(j+1u);
        s->cal.a_scale[j]=1.002f;
        s->cal.w_scale[j]=0.998f;
        s->cal.w_slope[j]=0.0001f;
        s->age_us[j]=UINT32_MAX;
    }
    SensorBus b=bus(s);
    s->initialized=icm_init(&b)==S_OK && cal_valid(&s->cal)
        && lis_init(&b,0x1e)==S_OK && bmp_init(&s->bmp,&b,0x76)==S_OK
        && nav15_init(&s->nav,&origin,0u-5000u);
    s->reason=s->initialized?O10_OK:O10_SENSOR;
}

static bool valid_truth(const O10Truth *t,bool extended)
{
    if(!t) return false;
    double norm=0;
    for(unsigned j=0;j<4u;j++) norm+=t->q[j]*t->q[j];
    if(!(fabs(norm-1.0)<=0.001)) return false;
    for(unsigned j=0;j<3u;j++) {
        if(!(fabs(t->p[j])<=(extended&&j==0u?4700.:3500.) && fabs(t->v[j])<=120.0 &&
             fabs(t->omega[j])<=16.0 && fabs(t->specific_force[j])<=100.0)) return false;
    }
    return true;
}

/* Rotate a NED vector into the body frame with the conjugate quaternion. */
static void body(const double q[4],const double vector[3],double out[3])
{
    double a=q[0],x=q[1],y=q[2],z=q[3];
    double dx=2*(y*vector[2]-z*vector[1]);
    double dy=2*(z*vector[0]-x*vector[2]);
    double dz=2*(x*vector[1]-y*vector[0]);
    out[0]=vector[0]-a*dx+y*dz-z*dy;
    out[1]=vector[1]-a*dy+z*dx-x*dz;
    out[2]=vector[2]-a*dz+x*dy-y*dx;
}

/* Fixed sensor imperfections are generated independently of the calibration
   record. An incorrect record cannot silently change the simulated sensor. */
static SResult inertial(O10State *s,const SensorBus *b,const O10Truth *t,unsigned frame)
{
    s->icm[0x2d]=8;
    be16(s->icm+0x1d,2.0*132.48);
    for(unsigned j=0;j<3u;j++) {
        double a=t->specific_force[j]/1.002+0.025*(j+1u)+0.004*noise(s,O10_IMU);
        double w=t->omega[j]/0.998-0.001*(j+1u)+0.0002+0.0003*noise(s,O10_IMU);
        be16(s->icm+0x1f+2*j,a*(8192.0/9.80665));
        be16(s->icm+0x25+2*j,w*(32768.0/(500.0*0.01745329252)));
    }
    SResult r=frame%40u?S_OK:icm_config_check(b);
    ImuData raw;
    if(r==S_OK) r=icm_read(b,s->now,&raw);
    if(r==S_OK) r=cal_apply(&s->cal,&raw,&s->imu);
    return r;
}

static SResult magnetic(O10State *s,const SensorBus *b,const O10Truth *t,unsigned fault,Magnetic *m)
{
    const double field[3]={24.0,1.0,39.0};
    double local[3];
    body(t->q,field,local);
    for(unsigned j=0;j<3u;j++) {
        double raw=(local[j]+0.05*noise(s,O10_MAG))*68.42;
        le16(s->lis+0x28+2*j,(uint16_t)lround(raw));
    }
    s->lis[0x27]=fault==O10_MAG_OVERRUN?0x88:8;
    return lis_read(b,0x1e,s->now,m);
}
static SResult gps(O10State *s,const O10Truth *t,unsigned frame,unsigned fault,NavPvt *g)
{
    if(fault==O10_GNSS_GAP) return S_STALE;
    uint8_t wire[100]={0xb5,0x62,1,7,92,0};
    uint8_t *p=wire+6;
    le32(p,(frame%120960000u)*5u);
    p[20]=3; p[21]=1; p[23]=12;
    double n=t->p[0]+0.025*noise(s,O10_GNSS);
    double e=t->p[1]+0.025*noise(s,O10_GNSS);
    double d=t->p[2]+0.04*noise(s,O10_GNSS);
    le32(p+24,(uint32_t)(origin.lon0+lround(e/(0.011131949*origin.cos_lat))));
    le32(p+28,(uint32_t)(origin.lat0+lround(n/0.011131949)));
    le32(p+36,(uint32_t)lround(-1000.0*d));
    le32(p+40,300u); le32(p+44,400u);
    for(unsigned j=0;j<3u;j++) {
        double speed=t->v[j]+0.008*noise(s,O10_GNSS);
        le32(p+48+4*j,(uint32_t)lround(1000.0*speed));
    }
    for(unsigned j=2;j<98u;j++) {
        wire[98]=(uint8_t)(wire[98]+wire[j]);
        wire[99]=(uint8_t)(wire[99]+wire[98]);
    }
    if(fault==O10_GNSS_CRC) wire[99]^=1u;
    SResult r=S_WAIT;
    for(unsigned j=0;j<100u;j++) r=ubx_push(&s->ubx,wire[j],s->now);
    if(r!=S_OK) return r;
    if(!ubx_valid(&s->ubx,s->now)) return S_STALE;
    *g=s->ubx.last;
    return S_OK;
}

static SResult differential(O10State *s,const SensorBus *b,const O10Truth *t,unsigned fault,
                            const double *pressure_pa)
{
    double local[3];
    body(t->q,t->v,local);
    double forward=fmax(0.0,local[0]);
    double pa=(pressure_pa?*pressure_pa:0.5*1.225*forward*forward)+0.2*noise(s,O10_DP);
    uint32_t code=8192u+(uint32_t)lround(pa*(6553.6/6894.7573));
    if(code>16383u) code=16383u;
    s->dp[0]=(uint8_t)(code>>8); s->dp[1]=(uint8_t)code;
    s->dp[2]=96; s->dp[3]=0;
    if(fault==O10_DP_STALE) s->dp[0]|=0x80u;
    SResult r=dp_read(b,s->now,&s->differential);
    if(r==S_OK) s->airspeed_m_s=sqrt(2.0*fmax(0.0,s->differential.pa)/1.225);
    return r;
}

/* Capture the pressure at trigger time. The driver returns that timestamp
   after three ticks. Restore the pre-trigger state and replay at most four
   calibrated input records. No held measurement is retagged as current. */
static SResult start_pressure(O10State *s,const SensorBus *b,const O10Truth *t,unsigned fault)
{
    if(s->bmp.busy)return S_WAIT;
    double pa=101325.0*(1.0+t->p[2]/8434.5)+0.4*noise(s,O10_BARO);
    if(pa<30000.0 || pa>110000.0) return S_BAD;
    uint32_t raw=1048576u-(uint32_t)lround(pa*6.0);
    if(fault==O10_BARO_BAD) raw=0x80000u;
    be20(s->bmp_reg+0xf7,raw);
    be20(s->bmp_reg+0xfa,448000u);
    s->prior=s->nav;
    s->used=0;
    return bmp_trigger(&s->bmp,b,s->now);
}
static bool pressure_update(O10State *s,const SensorBus *b)
{
    if(!s->bmp.busy || s->now-s->bmp.since<15000u) return true;
    Pressure p;
    SResult r=bmp_read(&s->bmp,b,s->now,&p);
    record(s,O10_BARO,r);
    if(r!=S_OK) {
        /* One read slot per trigger. A failed status read may leave the
         * underlying driver busy. Abandon this synthetic conversion and
         * its replay window before accepting another trigger. Never mark
         * a missing observation as fresh. Real hardware needs a verified
         * bus reset and resynchronisation procedure. */
        s->bmp.busy=false;
        s->used=0;
        return true;
    }
    if(!s->used || p.us!=s->history[0].imu.us) return false;
    s->history[0].baro=p;
    s->history[0].valid|=OBS_BARO;
    Nav15 revised=s->prior;
    for(unsigned i=0;i<s->used;i++)
        if(!nav15_step(&revised,&s->history[i])) return false;
    s->nav=revised;
    return true;
}
static bool stop(O10State *s,unsigned reason)
{
    s->latched=true;
    s->reason=reason;
    return false;
}
static bool quality(O10State *s,const uint32_t previous[3],const uint32_t rejected[3])
{
    const uint32_t warn[3]={45000u,50000u,150000u};
    const uint32_t limit[3]={500000u,500000u,3500000u};
    bool ok=true;
    s->degraded=0;
    for(unsigned j=0;j<3u;j++) {
        uint32_t age=s->now;
        if(s->nav.accepted[j]) {
            /* Saturate stale data age. A timer wrap must not renew a fix. */
            if(s->nav.accepted[j]!=previous[j]) age=s->now-s->nav.seen[j];
            else age=s->age_us[j]>UINT32_MAX-5000u?UINT32_MAX:s->age_us[j]+5000u;
        } else if(s->next>858994u) age=UINT32_MAX;
        s->age_us[j]=s->nav.accepted[j]?age:UINT32_MAX;
        if(!s->nav.accepted[j] || age>warn[j] || s->nav.rejected[j]!=rejected[j] ||
           (s->status[j]!=S_OK && s->status[j]!=S_WAIT)) s->degraded|=1u<<j;
        if(age>limit[j]) ok=false;
    }
    return ok;
}
static bool observe(O10State *s,unsigned frame,const O10Truth *truth,unsigned fault,
              const double *pressure_pa,double p[3],double v[3],double q[4],double omega[3])
{
    if(!s) return false;
    s->available=false;
    if(!s->initialized || s->latched) return false;
    if(frame!=s->next) return stop(s,O10_ORDER);
    if(!p || !v || !q || !omega || fault>=O12_FAULT_COUNT || !valid_truth(truth,pressure_pa!=NULL))
        return stop(s,O10_INPUT);
    s->next++;
    s->now=frame*5000u;
    uint32_t previous[3],rejected[3];
    memcpy(previous,s->nav.accepted,sizeof previous);
    memcpy(rejected,s->nav.rejected,sizeof rejected);
    for(unsigned j=0;j<O10_DEVICES;j++) s->status[j]=S_WAIT;
    SensorBus b=bus(s);
    s->blocked_i2c=blocked(fault);
    NavInput in={0};
    s->fail_spi=fault==O10_IMU_IO;
    SResult ir=inertial(s,&b,truth,frame);
    record(s,O10_IMU,ir);
    if(frame%5u==0u) {
        SResult r=magnetic(s,&b,truth,fault,&in.mag);
        record(s,O10_MAG,r);
        if(r==S_OK) in.valid|=OBS_MAG;
    }
    if(frame%20u==0u) {
        SResult r=gps(s,truth,frame,fault,&in.gps);
        record(s,O10_GNSS,r);
        if(r==S_OK) in.valid|=OBS_GPS;
    }
    if(frame%4u==0u) {
        record(s,O10_DP,differential(s,&b,truth,fault,pressure_pa));
        if(ir==S_OK) {
            SResult r=start_pressure(s,&b,truth,fault);
            if(r!=S_OK) record(s,O10_BARO,r);
        }
    }
    if(ir==S_OK) {
        in.imu=s->imu;
        if(s->bmp.busy) {
            if(s->used>=4u) return stop(s,O10_FILTER);
            s->history[s->used++]=in;
        }
        if(!nav15_step(&s->nav,&in)) return stop(s,O10_FILTER);
    }
    if(!pressure_update(s,&b)) return stop(s,O10_FILTER);
    bool ok=quality(s,previous,rejected);
    if(ir!=S_OK) {
        s->nav.fresh=0;
        s->reason=O10_SENSOR;
        if(ir!=S_IO || s->now-s->nav.now>=10000u) return stop(s,O10_SENSOR);
        return false;
    }
    if(!ok) { s->reason=O10_EXPIRED; return false; }
    double norm=0;
    for(unsigned j=0;j<4u;j++) norm+=(double)s->nav.q[j]*s->nav.q[j];
    if(!(norm>0.999 && norm<1.001)) return stop(s,O10_FILTER);
    norm=sqrt(norm);
    for(unsigned j=0;j<4u;j++) q[j]=s->nav.q[j]/norm;
    for(unsigned j=0;j<3u;j++) {
        p[j]=s->nav.p[j]; v[j]=s->nav.v[j];
        omega[j]=(double)in.imu.w[j]-s->nav.bg[j];
    }
    s->reason=O10_OK;
    s->available=true;
    return true;
}
bool o10_step(O10State *s,unsigned frame,const O10Truth *truth,unsigned fault,
              double p[3],double v[3],double q[4],double omega[3])
{
    return observe(s,frame,truth,fault,NULL,p,v,q,omega);
}
bool o11_step_air(O10State *s,unsigned frame,const O10Truth *truth,unsigned fault,
                  double pressure_pa,double p[3],double v[3],double q[4],double omega[3])
{
    if(!isfinite(pressure_pa)||pressure_pa<0.||pressure_pa>20000.)return false;
    return observe(s,frame,truth,fault,&pressure_pa,p,v,q,omega);
}

bool o11_down_accel(const O10State *s,double *out)
{
    if(!s||!out||!s->available||s->status[O10_IMU]!=S_OK||s->now!=s->imu.us)return false;
    const float *q=s->nav.q;
    const double down[3]={2.*(q[1]*q[3]-q[0]*q[2]),2.*(q[0]*q[1]+q[2]*q[3]),
                          1.-2.*(q[1]*q[1]+q[2]*q[2])};
    double a=9.80665;
    for(unsigned j=0;j<3;j++)a+=down[j]*(s->imu.a[j]-s->nav.ba[j]);
    if(!(fabs(a)<35.))return false;
    *out=a;
    return true;
}
