#include "device_model.h"
#include "bus.h"
static unsigned executed;
#define CHECK(x) do { executed++; if(!(x)) return __LINE__; } while(0)
static bool near(float a,float b,float e) { return a>b-e && a<b+e; }
static void store32(uint8_t *p,uint32_t n)
{
    for(unsigned j=0;j<4;j++) p[j]=(uint8_t)(n>>(8*j));
}
static SResult nav_packet(Ubx *u,uint8_t *pkt,uint32_t now,bool bad)
{
    uint8_t a=0,b=0;
    for(unsigned i=2;i<98;i++) { a=(uint8_t)(a+pkt[i]); b=(uint8_t)(b+a); }
    pkt[98]=a;
    pkt[99]=bad?(uint8_t)(b^1u):b;
    SResult r=S_WAIT;
    for(unsigned j=0;j<100;j++) r=ubx_push(u,pkt[j],now);
    return r;
}
static unsigned sensors_test(void)
{
    Devices d;
    SensorBus b;
    ImuData v={};
    devices_init(&d,&b);
    d.imu[0x75]=0;
    CHECK(icm_init(&b)==S_ID && d.delay==0);
    devices_init(&d,&b);
    d.no_reset=true;
    CHECK(icm_init(&b)==S_TIMEOUT);
    d.no_reset=false;
    CHECK(icm_init(&b)==S_OK && d.delay>=53000);
    CHECK(d.imu[0x4e]==15 && d.imu[0x4f]==0x46 && d.imu[0x50]==0x46);
    d.wrong_cfg=true;
    CHECK(icm_config_check(&b)==S_CONFIG);
    d.wrong_cfg=false;
    CHECK(icm_read(&b,1,&v)==S_WAIT);
    d.imu[0x2d]=8; d.imu[0x23]=0xe0; d.imu[0x25]=0x40;
    CHECK(icm_read(&b,2,&v)==S_OK && v.us==2);
    CHECK(near(v.a[2],-9.80665f,.0001f) && near(v.w[0],4.36332f,.0001f));
    d.imu[0x2d]=8; d.imu[0x25]=0x80;
    CHECK(icm_read(&b,3,&v)==S_CLIP && v.us==2);
    d.fail_spi=true;
    CHECK(icm_read(&b,4,&v)==S_IO && v.us==2);
    devices_init(&d,&b);
    Bmp dev;
    Pressure pressure={};
    CHECK(bmp_init(&dev,&b,0x75)==S_CONFIG);
    CHECK(bmp_init(&dev,&b,0x76)==S_OK && dev.k[1]==26435 && dev.k[4]==-10685);
    CHECK(bmp_convert(&dev,415148,519888,&pressure)==S_OK);
    CHECK(near(pressure.pa,100653.26f,.10f) && near(pressure.temp_c,25.082f,.01f));
    CHECK(bmp_convert(&dev,0x80000,519888,&pressure)==S_BAD);
    CHECK(bmp_trigger(&dev,&b,0u-10000u)==S_OK);
    CHECK(bmp_trigger(&dev,&b,0)==S_WAIT);
    CHECK(bmp_read(&dev,&b,1000,&pressure)==S_WAIT);
    d.busy=true;
    CHECK(bmp_read(&dev,&b,4000,&pressure)==S_WAIT);
    CHECK(bmp_read(&dev,&b,15000,&pressure)==S_TIMEOUT && !dev.busy);
    d.busy=false;
    d.bmp[0x8e]=0; d.bmp[0x8f]=0;
    CHECK(bmp_init(&dev,&b,0x76)==S_CONFIG);
    d.bmp[0xd0]=0x60;
    CHECK(bmp_init(&dev,&b,0x76)==S_ID);
    Magnetic mag={};
    CHECK(lis_init(&b,0x1e)==S_OK && d.mag[0x24]==0x40 && d.mag[0x22]==0);
    CHECK(lis_read(&b,0x1e,42,&mag)==S_WAIT);
    d.mag[0x27]=8; d.mag[0x28]=0xba; d.mag[0x29]=0x1a;
    d.mag[0x2a]=0x46; d.mag[0x2b]=0xe5;
    CHECK(lis_read(&b,0x1e,43,&mag)==S_OK);
    CHECK(near(mag.ut[0],100,.001f) && near(mag.ut[1],-100,.001f));
    d.mag[0x27]=0x88;
    CHECK(lis_read(&b,0x1e,44,&mag)==S_OVERRUN && mag.us==43 && !d.mag[0x27]);
    d.mag[0x0f]=0;
    CHECK(lis_init(&b,0x1e)==S_ID);
    d.dp[0]=0x20; d.dp[2]=0x60;
    CHECK(dp_read(&b,1,&pressure)==S_OK && near(pressure.pa,0,.01f));
    CHECK(near(pressure.temp_c,25.0366f,.01f));
    d.dp[0]=0x30;
    CHECK(dp_read(&b,2,&pressure)==S_OK && near(pressure.pa,4309.224f,.1f));
    d.dp[0]=0x80;
    CHECK(dp_read(&b,3,&pressure)==S_STALE && pressure.us==2);
    d.dp[0]=0xc0;
    CHECK(dp_read(&b,4,&pressure)==S_BAD && pressure.us==2);
    d.dp[0]=0;
    CHECK(dp_read(&b,5,&pressure)==S_CLIP);
    d.fail_i2c=true;
    CHECK(dp_read(&b,6,&pressure)==S_IO);
    Ubx nav={};
    uint8_t r[100]={0xb5,0x62,1,7,92,0};
    uint8_t *p=r+6;
    p[20]=3; p[21]=1; p[23]=12;
    store32(p,604799900); store32(p+24,(uint32_t)-1221234567);
    store32(p+28,355000000); store32(p+56,(uint32_t)-257);
    CHECK(ubx_push(&nav,0xb5,0)==S_WAIT);
    CHECK(nav_packet(&nav,r,0u-100u,false)==S_OK && nav.last.sv==12);
    CHECK(nav.last.lon_e7==-1221234567 && nav.last.vel_mm_s[2]==-257);
    CHECK(ubx_valid(&nav,500u) && !ubx_valid(&nav,500000u));
    CHECK(nav_packet(&nav,r,1,false)==S_STALE);
    store32(p,100);
    CHECK(nav_packet(&nav,r,2,false)==S_OK && nav.good==2);
    CHECK(nav_packet(&nav,r,3,true)==S_CHECKSUM && nav.bad==1);
    p[78]=1;
    CHECK(nav_packet(&nav,r,4,false)==S_NOFIX && !ubx_valid(&nav,4));
    p[78]=0; p[20]=2;
    CHECK(nav_packet(&nav,r,5,false)==S_NOFIX);
    p[20]=3;
    r[4]=255;
    for(unsigned j=0;j<5;j++) (void)ubx_push(&nav,r[j],6);
    CHECK(ubx_push(&nav,0,6)==S_BAD);
    r[4]=92;
    CHECK(nav_packet(&nav,r,8,false)==S_OK);
    ImuCal cal;
    cal_identity(&cal);
    CHECK(cal_valid(&cal));
    cal.axis[0]=-1;
    CHECK(!cal_valid(&cal));
    cal.axis[0]=2; cal.axis[1]=-1;
    cal.w_slope[0]=.001f;
    v.temp_c=35;
    ImuData corrected;
    CHECK(cal_apply(&cal,&v,&corrected)==S_OK);
    CHECK(near(corrected.w[1],-4.35332f,.0001f));
    cal.axis[1]=2;
    CHECK(!cal_valid(&cal));
    HoverAhrs h={};
    ImuData level={.a={0,0,-9.80665f},.us=40000};
    Pressure ref={.pa=101325,.us=40000};
    Sample out;
    CHECK(hover_observe(&h,&level,&ref,&out)==S_OK && near(out.accel_up,0,.001f));
    CHECK(hover_observe(&h,&level,&ref,&out)==S_STALE);
    level.us+=5000;
    ref.us=0;
    CHECK(hover_observe(&h,&level,&ref,&out)==S_STALE);
    return 0;
}
extern "C" {
uint8_t sensor_result[8];
}
extern "C" void run_sensor_tests(void)
{
    executed=0;
    unsigned failed=sensors_test();
    store32(sensor_result,failed);
    store32(sensor_result+4,executed);
}
#ifdef SENSOR_HOST
#include <stdio.h>
int main(void)
{
    unsigned failed=sensors_test();
    printf("sensor checks=%u failing_line=%u\n",executed,failed);
    return failed?1:0;
}
#endif
