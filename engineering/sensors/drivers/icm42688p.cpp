#include "bus.h"
/* ICM-42688-P bank 0, direct registers, SPI mode 0, MSB first. */
enum { DEVICE_CONFIG=0x11, TEMP_H=0x1d, INT_STATUS=0x2d, POWER=0x4e,
       GYRO=0x4f, ACCEL=0x50, WHO=0x75, BANK=0x76 };
enum { RATE_500DPS_1KHZ=0x46, ACC_4G_1KHZ=0x46, BOTH_LN=0x0f };

static bool write_one(const SensorBus *b,uint8_t reg,uint8_t v)
{
    uint8_t tx[2]={reg,v},rx[2];
    return b->spi(b->ctx,tx,rx,2);
}
static bool read_regs(const SensorBus *b,uint8_t reg,uint8_t *dst,size_t n)
{
    uint8_t tx[15]={},rx[15];
    if(n==0 || n>14) return false;
    tx[0]=(uint8_t)(reg|0x80u);
    if(!b->spi(b->ctx,tx,rx,n+1)) return false;
    for(size_t i=0;i<n;i++) dst[i]=rx[i+1];
    return true;
}
static SResult identity(const SensorBus *b)
{
    uint8_t id;
    if(!read_regs(b,WHO,&id,1)) return S_IO;
    return id==0x47?S_OK:S_ID;
}
SResult icm_config_check(const SensorBus *b)
{
    uint8_t cfg[3];
    if(!read_regs(b,POWER,cfg,3)) return S_IO;
    if(cfg[0]!=BOTH_LN || cfg[1]!=RATE_500DPS_1KHZ || cfg[2]!=ACC_4G_1KHZ)
        return S_CONFIG;
    return S_OK;
}
SResult icm_init(const SensorBus *b)
{
    SResult id=identity(b);
    if(id!=S_OK) return id;
    if(!write_one(b,BANK,0) || !write_one(b,DEVICE_CONFIG,1)) return S_IO;
    if(!b->sleep_us(b->ctx,3000)) return S_IO;
    uint8_t status;
    if(!read_regs(b,INT_STATUS,&status,1)) return S_IO;
    if(!(status&0x10u)) return S_TIMEOUT;
    if(!write_one(b,GYRO,RATE_500DPS_1KHZ) ||
       !write_one(b,ACCEL,ACC_4G_1KHZ) || !write_one(b,POWER,BOTH_LN)) return S_IO;
    if(!b->sleep_us(b->ctx,50000)) return S_IO;
    return icm_config_check(b);
}
SResult icm_read(const SensorBus *b,uint32_t now,ImuData *out)
{
    uint8_t st,d[14];
    if(!read_regs(b,INT_STATUS,&st,1)) return S_IO;
    if(st&0x10u) return S_CONFIG; /* unexpected reset */
    if(!(st&8u)) return S_WAIT;
    if(!read_regs(b,TEMP_H,d,sizeof d)) return S_IO;
    ImuData v;
    v.us=now;
    v.temp_c=25.0f+(float)be16s(d)/132.48f;
    if(!fits(v.temp_c,-40,85)) return S_BAD;
    for(unsigned j=0;j<3;j++) {
        int32_t a=be16s(d+2+2*j),w=be16s(d+8+2*j);
        if(a<=-32767 || a>=32767 || w<=-32767 || w>=32767) return S_CLIP;
        v.a[j]=(float)a*(9.80665f/8192.0f);
        v.w[j]=(float)w*(0.01745329252f*500.0f/32768.0f);
    }
    *out=v;
    return S_OK;
}
