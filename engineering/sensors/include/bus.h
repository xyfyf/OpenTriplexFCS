#ifndef T6_BUS_H
#define T6_BUS_H
#include "sensors.h"
static inline bool fits(float x,float lo,float hi) { return x>=lo && x<=hi; }
static inline int32_t sx16(uint32_t v) { return v>=32768u?(int32_t)v-65536:(int32_t)v; }
static inline uint32_t le16u(const uint8_t *r) { return (uint32_t)r[0]+((uint32_t)r[1]<<8); }
static inline int32_t be16s(const uint8_t *r) { return sx16((uint32_t)r[0]*256u+r[1]); }
static inline bool reg_read(const SensorBus *b,uint8_t id,uint8_t reg,uint8_t *p,size_t n)
{
    return b->i2c(b->ctx,id,&reg,1,p,n);
}
static inline bool reg_write(const SensorBus *b,uint8_t id,uint8_t reg,uint8_t val)
{
    uint8_t t[2]={reg,val};
    return b->i2c(b->ctx,id,t,2,NULL,0);
}
#endif
