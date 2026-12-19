#include "nav15.h"
/* Test-only compact mailbox. Integer input is always little endian. */
extern "C" {
uint8_t nav_in[80],nav_out[96];
}
static Nav15 state;
static uint32_t get(unsigned i)
{
    const uint8_t *p=nav_in+4*i;
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static int32_t value(unsigned i)
{
    uint32_t x=get(i);
    return x<=INT32_MAX?(int32_t)x:-1-(int32_t)(UINT32_MAX-x);
}
static void put(unsigned i,uint32_t x)
{
    for(unsigned k=0;k<4;k++) nav_out[4*i+k]=(uint8_t)(x>>(8*k));
}
static void sample(unsigned i,float x)
{
    /* Diagnostic only. Prevent invalid conversions on filter failure. */
    put(i,x>=-10000 && x<=10000?(uint32_t)(int32_t)(x*100000):0x80000000u);
}
extern "C" void nav_reset(void)
{
    NavOrigin ref={300000000,1100000000,100000,.8660254f,101325,{22,0,41}};
    (void)nav15_init(&state,&ref,0u-5000u);
}
extern "C" void nav_tick(void)
{
    NavInput in={};
    uint32_t now=get(0);
    in.valid=get(1);
    in.imu.us=now; in.mag.us=now; in.baro.us=now-get(19);
    for(unsigned j=0;j<3;j++) {
        in.imu.a[j]=(float)value(j+2)*1e-6f;
        in.imu.w[j]=(float)value(j+5)*1e-6f;
        in.mag.ut[j]=(float)value(j+8)*.001f;
        in.gps.vel_mm_s[j]=value(j+15);
    }
    in.baro.pa=(float)value(11)*.001f;
    in.gps.local_us=now; in.gps.tow_ms=get(18);
    in.gps.lat_e7=value(12); in.gps.lon_e7=value(13); in.gps.msl_mm=value(14);
    in.gps.hacc_mm=400; in.gps.vacc_mm=700; in.gps.fix=3; in.gps.sv=10;
    bool ok=nav15_step(&state,&in);
    put(0,ok?1u:0u); put(1,state.fresh);
    for(unsigned j=0;j<3;j++) {
        sample(2+j,state.p[j]); sample(5+j,state.v[j]);
        sample(12+j,state.ba[j]); sample(15+j,state.bg[j]);
        put(18+j,state.accepted[j]); put(21+j,state.rejected[j]);
    }
    for(unsigned j=0;j<4;j++) sample(8+j,state.q[j]);
}

#ifdef NAV_HOST
#include <stdio.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
int main(void)
{
#ifdef _WIN32
    if(_setmode(_fileno(stdin),_O_BINARY)<0 || _setmode(_fileno(stdout),_O_BINARY)<0) return 2;
#endif
    nav_reset();
    for(;;) {
        size_t n=fread(nav_in,1,80,stdin);
        if(!n && feof(stdin)) return 0;
        if(n!=80) return 3;
        nav_tick();
        if(fwrite(nav_out,1,96,stdout)!=96) return 4;
        /* Test ABI: expose covariance to an independent numerical checker. */
        if(fwrite(state.cov,sizeof(float),225,stdout)!=225) return 5;
    }
}
#endif
