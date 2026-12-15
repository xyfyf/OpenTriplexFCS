#include "bus.h"
/* Only MS4525DO differential +/-1 psi, transfer A, 7-bit address 0x28.
   Positive sign follows increasing ADC code. Verify tubing separately. */
SResult dp_read(const SensorBus *b,uint32_t now,Pressure *out)
{
    uint8_t r[4];
    if(!b->i2c(b->ctx,0x28,NULL,0,r,4)) return S_IO;
    unsigned st=r[0]>>6;
    if(st==2) return S_STALE;
    if(st!=0) return S_BAD;
    uint32_t p=((uint32_t)(r[0]&63u)<<8)|r[1];
    uint32_t t=((uint32_t)r[2]<<3)|(r[3]>>5);
    if(p<1638u || p>14746u) return S_CLIP;
    float temp=(float)t*(200.0f/2047.0f)-50.0f;
    if(!fits(temp,-40,125)) return S_BAD;
    out->pa=((float)p-8192.0f)*(6894.7573f/6553.6f);
    out->temp_c=temp;
    out->us=now;
    return S_OK;
}
