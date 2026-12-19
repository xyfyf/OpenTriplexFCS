/* Register fixture, not a timing or electrical model. */
#include "device_model.h"
static bool spi(void *ctx,const uint8_t *tx,uint8_t *rx,size_t n)
{
    auto *d=static_cast<Devices *>(ctx);
    d->spi_count++;
    if(d->fail_spi || n<2 || n>15) return false;
    unsigned addr=tx[0]&127u;
    if(addr+n-1>128) return false;
    if(tx[0]&0x80u) {
        rx[0]=0;
        for(size_t i=1;i<n;i++) rx[i]=d->imu[addr+i-1];
        if(addr==0x2d) d->imu[addr]=0;
        if(addr==0x4e && d->wrong_cfg) rx[1]=0;
    } else {
        if(n!=2) return false;
        d->imu[addr]=tx[1];
        if(addr==0x11 && tx[1]==1) d->imu[0x2d]=d->no_reset?0:0x10;
    }
    return true;
}
static bool i2c(void *ctx,uint8_t a,const uint8_t *tx,size_t m,uint8_t *rx,size_t n)
{
    auto *d=static_cast<Devices *>(ctx);
    d->i2c_count++;
    if(d->fail_i2c) return false;
    if(a==0x28) {
        if(m!=0 || n!=4) return false;
        for(unsigned j=0;j<4;j++) rx[j]=d->dp[j];
        return true;
    }
    if(a!=0x76 && a!=0x1e) return false;
    if(m!=1 && m!=2) return false;
    bool mag=a==0x1e;
    unsigned reg=mag?(tx[0]&127u):tx[0];
    if(mag && n>1 && !(tx[0]&128u)) return false;
    if(n>24 || reg+n>(mag?128u:256u)) return false;
    uint8_t *map=mag?d->mag:d->bmp;
    if(m==2) {
        if(n) return false;
        if(!mag && reg==0xf4 && tx[1]!=0x29) return false;
        if(!mag && reg==0xf4) {
            for(unsigned j=0;j<6;j++) d->bmp[0xf7+j]=d->pending[j];
        }
        map[reg]=tx[1];
        return true;
    }
    for(size_t i=0;i<n;i++) rx[i]=map[reg+i];
    if(!mag && reg==0xf3 && n) rx[0]=d->busy?8:0;
    if(mag && reg==0x28) d->mag[0x27]=0;
    return true;
}
static bool delay(void *ctx,uint32_t us)
{
    auto *d=static_cast<Devices *>(ctx);
    d->delay+=us;
    return true;
}
void devices_init(Devices *d,SensorBus *b)
{
    static const int32_t trim[12]={27504,26435,-1000,36477,-10685,3024,2855,
                                  140,-7,15500,-14600,6000};
    for(size_t i=0;i<sizeof *d;i++) ((unsigned char *)d)[i]=0;
    d->imu[0x75]=0x47;
    d->bmp[0xd0]=0x58;
    d->mag[0x0f]=0x3d;
    for(unsigned j=0;j<12;j++) {
        d->bmp[0x88+2*j]=(uint8_t)trim[j];
        d->bmp[0x89+2*j]=(uint8_t)((uint32_t)trim[j]>>8);
    }
    b->ctx=d; b->spi=spi; b->i2c=i2c; b->sleep_us=delay;
}
void devices_raw(Devices *d,const uint8_t *raw)
{
    /* 1 status + 14 IMU data + 6 pressure data + 1 transport fault byte */
    d->imu[0x2d]=raw[0];
    for(unsigned j=0;j<14;j++) d->imu[0x1d+j]=raw[1+j];
    for(unsigned j=0;j<6;j++) d->pending[j]=raw[15+j];
    d->fail_spi=(raw[21]&1u)!=0;
    d->fail_i2c=(raw[21]&2u)!=0;
    d->busy=(raw[21]&4u)!=0;
    d->wrong_cfg=(raw[21]&8u)!=0;
}
