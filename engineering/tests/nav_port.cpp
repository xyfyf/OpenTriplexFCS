/* Host-only, synthetic sensor adapter for three separate navigation states. */
#include "frame.h"
#include "nav15.h"
static Nav15 lane[3];
extern "C" PORT void nav_start8(void)
{
    NavOrigin ref={300000000,1100000000,100000,.8660254f,101325,{22,0,41}};
    for(unsigned i=0;i<3;i++) (void)nav15_init(&lane[i],&ref,0u-5000u);
}
extern "C" PORT int nav_step8(unsigned idx,uint32_t now,unsigned obs,const double z[16],double x[13])
{
    if(idx>=3) return 0;
    Nav15 *s=&lane[idx];
    NavInput in={};
    in.valid=obs;
    in.imu.us=now; in.baro.us=now; in.mag.us=now;
    for(unsigned j=0;j<3;j++) {
        in.imu.a[j]=(float)z[j];
        in.imu.w[j]=(float)z[3+j];
        in.mag.ut[j]=(float)z[6+j];
        in.gps.vel_mm_s[j]=(int32_t)(z[13+j]*1000);
    }
    in.baro.pa=(float)z[9];
    in.gps.local_us=now; in.gps.tow_ms=now/1000;
    in.gps.lat_e7=300000000+(int32_t)(z[10]/.011131949);
    in.gps.lon_e7=1100000000+(int32_t)(z[11]/(.011131949*.8660254));
    in.gps.msl_mm=100000-(int32_t)(z[12]*1000);
    in.gps.hacc_mm=400; in.gps.vacc_mm=700; in.gps.fix=3; in.gps.sv=10;
    if(!nav15_step(s,&in)) return 0;
    for(unsigned j=0;j<3;j++){
        x[j]=s->p[j]; x[j+3]=s->v[j]; x[j+10]=z[3+j]-s->bg[j];
    }
    for(unsigned j=0;j<4;j++) x[j+6]=s->q[j];
    return 1;
}
