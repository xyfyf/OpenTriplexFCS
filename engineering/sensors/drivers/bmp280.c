#include "bus.h"
enum { TRIM=0x88, ID=0xd0, RESET=0xe0, STATUS=0xf3, CTRL=0xf4, DATA=0xf7 };
static uint32_t adc20(const uint8_t *p)
{
    return ((uint32_t)p[0]<<12)|((uint32_t)p[1]<<4)|(p[2]>>4);
}
SResult bmp_init(Bmp *dev,const SensorBus *b,uint8_t addr)
{
    if(addr!=0x76 && addr!=0x77) return S_CONFIG;
    uint8_t id,st,d[24],again[24];
    if(!reg_read(b,addr,ID,&id,1)) return S_IO;
    if(id!=0x58) return S_ID;
    if(!reg_write(b,addr,RESET,0xb6) || !b->sleep_us(b->ctx,5000)) return S_IO;
    if(!reg_read(b,addr,STATUS,&st,1)) return S_IO;
    if(st&9u) return S_TIMEOUT;
    if(!reg_read(b,addr,TRIM,d,24) || !reg_read(b,addr,TRIM,again,24)) return S_IO;
    for(unsigned j=0;j<24;j++) if(d[j]!=again[j]) return S_CONFIG;
    for(unsigned i=0;i<12;i++) {
        uint32_t v=le16u(d+2*i);
        dev->k[i]=(i==0 || i==3)?(int32_t)v:sx16(v);
    }
    if(dev->k[0]==0 || dev->k[0]==65535 || dev->k[3]==0 || dev->k[3]==65535)
        return S_CONFIG;
    dev->addr=addr;
    dev->busy=false;
    return S_OK;
}
SResult bmp_trigger(Bmp *dev,const SensorBus *b,uint32_t now)
{
    if(dev->busy) return S_WAIT;
    /* Forced conversion, x1 temperature, x2 pressure. */
    if(!reg_write(b,dev->addr,CTRL,0x29)) return S_IO;
    dev->since=now;
    dev->busy=true;
    return S_OK;
}
SResult bmp_convert(const Bmp *dev,uint32_t rp,uint32_t rt,Pressure *out)
{
    if(rp==0x80000 || rt==0x80000 || rp>0xfffff || rt>0xfffff) return S_BAD;
    /* Bosch BST-BMP280-DS001, appendix 8.1. Coefficients T1..3, P1..9. */
    float c[12];
    for(unsigned i=0;i<12;i++) c[i]=(float)dev->k[i];
    float t=(float)rt-16*c[0];
    float fine=t*c[1]/16384.0f+(t/131072.0f)*(t/131072.0f)*c[2];
    float temp=fine/5120.0f;
    if(!fits(temp,-40,85)) return S_BAD;
    float x=0.5f*(float)(int32_t)fine-64000.0f;
    float off=(x*x*c[8]/32768.0f+2*x*c[7])/4.0f+c[6]*65536.0f;
    float gain=c[3]*(1.0f+(c[5]*x*x/524288.0f+c[4]*x)/17179869184.0f);
    if(!(gain>1.0f)) return S_CONFIG;
    float p=(1048576.0f-(float)rp-off/4096.0f)*6250.0f/gain;
    p+=(c[11]*p*p/2147483648.0f+c[10]*p/32768.0f+c[9])/16.0f;
    if(!fits(p,30000,110000)) return S_BAD;
    out->pa=p;
    out->temp_c=temp;
    return S_OK;
}
SResult bmp_read(Bmp *dev,const SensorBus *b,uint32_t now,Pressure *out)
{
    if(!dev->busy || now-dev->since<12000u) return S_WAIT;
    if(now-dev->since>24000u) { dev->busy=false; return S_TIMEOUT; }
    uint8_t st,raw[6];
    if(!reg_read(b,dev->addr,STATUS,&st,1)) return S_IO;
    if(st&1u) { dev->busy=false; return S_CONFIG; }
    if(st&8u) return S_WAIT;
    dev->busy=false;
    if(!reg_read(b,dev->addr,DATA,raw,6)) return S_IO;
    Pressure p;
    SResult result=bmp_convert(dev,adc20(raw),adc20(raw+3),&p);
    if(result==S_OK) {
        p.us=dev->since; /* Conservative age from conversion request. */
        *out=p;
    }
    return result;
}
