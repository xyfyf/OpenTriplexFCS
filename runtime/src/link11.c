/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "link11.h"
#include <limits.h>

_Static_assert(CHAR_BIT==8&&UINT_MAX==UINT32_MAX,"32-bit transport integers");
static void put(uint8_t *p,uint32_t x)
{
    for(unsigned j=0;j<4;j++)p[j]=(uint8_t)(x>>(24u-8u*j));
}
static uint32_t get(const uint8_t *p)
{
    uint32_t x=0;
    for(unsigned j=0;j<4;j++)x=(x<<8)|p[j];
    return x;
}
static uint32_t crc32c(const uint8_t *p)
{
    uint32_t crc=UINT32_MAX;
    for(unsigned i=0;i<L11_SIZE-4u;i++){
        crc^=p[i];
        for(unsigned j=0;j<8;j++)
            crc=(crc>>1)^((crc&1u)?UINT32_C(0x82f63b78):0u);
    }
    return ~crc;
}
static int32_t signed_word(uint32_t u)
{
    return u<=INT32_MAX?(int32_t)u:-1-(int32_t)(UINT32_MAX-u);
}
static bool allowed(const L11Sample *s)
{
    if(!s->epoch||!s->profile||s->frame==UINT_MAX)return false;
    if(s->type==L11_INPUT){
        for(unsigned i=0;i<4;i++){
            int32_t bound=i==3?1000:5000;
            if(s->field[i]<-bound||s->field[i]>bound)return false;
        }
        return true;
    }
    if(s->type!=L11_PREPARED)return false;
    for(unsigned i=0;i<4;i++)if(s->field[i]<0||s->field[i]>65535)return false;
    return true;
}
bool l11_encode(const L11Sample *s,uint8_t wire[L11_SIZE])
{
    if(!wire||!s||!allowed(s))return false;
    put(wire,UINT32_C(0x4f544631)); /* OTF1 */
    put(wire+4,((uint32_t)L11_VERSION<<16)|s->type);
    put(wire+8,s->epoch);
    put(wire+12,s->frame);
    put(wire+16,s->profile);
    put(wire+20,(uint32_t)(s->timestamp_ns>>32));
    put(wire+24,(uint32_t)s->timestamp_ns);
    for(unsigned i=0;i<4;i++)put(wire+28+4*i,(uint32_t)s->field[i]);
    put(wire+44,crc32c(wire));
    return true;
}
unsigned l11_decode(const uint8_t *wire,unsigned size,unsigned type,
                    unsigned epoch,unsigned frame,unsigned profile,
                    uint64_t now_ns,L11Sample *out)
{
    if(!wire||!out||!epoch||!profile||
       (type!=L11_INPUT&&type!=L11_PREPARED))return L11_ARGUMENT;
    if(size!=L11_SIZE)return L11_LENGTH;
    if(get(wire+44)!=crc32c(wire))return L11_CRC;
    if(get(wire)!=UINT32_C(0x4f544631)||
       get(wire+4)!=(((uint32_t)L11_VERSION<<16)|type)||get(wire+16)!=profile)
        return L11_TYPE;
    if(get(wire+8)!=epoch)return L11_EPOCH;
    if(get(wire+12)!=frame)return L11_SEQUENCE;
    uint64_t t=((uint64_t)get(wire+20)<<32)|get(wire+24);
    if(t>now_ns||now_ns-t>L11_MAX_AGE_NS)return L11_TIME;
    L11Sample s={.type=type,.epoch=epoch,.frame=frame,.profile=profile,.timestamp_ns=t};
    for(unsigned i=0;i<4;i++)s.field[i]=signed_word(get(wire+28+4*i));
    if(!allowed(&s))return L11_RANGE;
    *out=s;
    return L11_OK;
}
