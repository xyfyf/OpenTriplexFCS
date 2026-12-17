/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic, big-endian sensor packets. No equipment protocol or I/O. */
#include "pad11.h"
#include <math.h>

static void put(uint8_t *p,uint32_t n)
{
    for(unsigned j=0;j<4;j++)p[j]=(uint8_t)(n>>(24u-8u*j));
}
static uint32_t get(const uint8_t *p)
{
    uint32_t v=0;
    for(unsigned j=0;j<4;j++)v=(v<<8)|p[j];
    return v;
}
static unsigned crc(const uint8_t *bytes)
{
    unsigned c=0xffff;
    for(unsigned i=0;i<Z11_BYTES-2u;i++){
        c^=(unsigned)bytes[i]<<8;
        for(unsigned j=0;j<8;j++)c=((c<<1)^((c&0x8000u)?0x1021u:0u))&0xffffu;
    }
    return c;
}
bool z11_pack(unsigned domain,unsigned captured,uint32_t a,uint32_t b,Z11Packet *out)
{
    if(!out||(domain!=Z11_RANGE&&domain!=Z11_PRESSURE)||captured>=40000u||
       captured%Z11_CYCLE)return false;
    uint8_t *buf=out->data;
    buf[0]=0x5a;
    buf[1]=(uint8_t)domain;
    put(buf+2,captured/Z11_CYCLE);
    put(buf+6,captured*5000u);
    put(buf+10,a);
    put(buf+14,b);
    unsigned check=crc(buf);
    buf[18]=(uint8_t)(check>>8);
    buf[19]=(uint8_t)check;
    out->count=Z11_BYTES;
    return true;
}
static unsigned decode(const Z11Packet *wire,unsigned domain,unsigned captured,double *down)
{
    if(wire->count!=Z11_BYTES)return Z11_SOURCE;
    const uint8_t *buf=wire->data;
    if(crc(buf)!=256u*buf[18]+buf[19])return Z11_INTEGRITY;
    if(buf[0]!=0x5a||buf[1]!=domain)return Z11_SOURCE;
    if(get(buf+2)!=captured/Z11_CYCLE||get(buf+6)!=captured*5000u)return Z11_ORDER;
    double a=(double)get(buf+10);
    double b=(double)get(buf+14);
    if(domain==Z11_RANGE){
        if(a<400.||a>6200.||b<950000.||b>1000000.)return Z11_GEOMETRY;
        *down=3.-a*b*1e-9;
    }else{
        if(a<8000000.||b<8000000.||a>11000000.||b>11000000.)return Z11_GEOMETRY;
        /* Illustrative constant density, short-column hydrostatic model. */
        *down=3.+(a-b)*.01/(1.225*9.80665);
    }
    return fabs(*down)<=2.?Z11_OK:Z11_GEOMETRY;
}
static unsigned stop(Z11Observer *s,unsigned fault)
{
    s->fault=fault;
    return fault;
}
bool z11_reset(Z11Observer *s,unsigned mode)
{
    if(!s)return false;
    *s=(Z11Observer){0};
    if(mode!=Z11_MONITOR&&mode!=Z11_LOCK)return false;
    s->initialized=true;
    s->mode=mode;
    return true;
}
unsigned z11_update(Z11Observer *s,unsigned k,const Z11Input *in,double primary)
{
    if(!s)return Z11_ORDER;
    if(s->fault)return s->fault;
    if(!in||!s->initialized||k>=40000u||k!=s->next)return stop(s,Z11_ORDER);
    if(!in->surveyed)return stop(s,Z11_COVERAGE);
    if(!(fabs(primary)<=8.))return stop(s,Z11_REFERENCE);
    unsigned phase=k%Z11_CYCLE;
    if((phase!=1u&&in->range.count)||(phase!=Z11_DELAY&&in->pressure.count))
        return stop(s,Z11_ORDER);
    if(k)s->position+=.005*s->speed;
    if(!phase){
        s->origin_sample=primary;
        s->predicted_m=s->position;
        s->valid_range=false;
    }else if(phase==1u){
        unsigned err=decode(&in->range,Z11_RANGE,k-1u,&s->range_m);
        if(err)return stop(s,err);
        s->valid_range=true;
    }else if(phase==Z11_DELAY){
        if(!s->valid_range)return stop(s,Z11_SOURCE);
        unsigned err=decode(&in->pressure,Z11_PRESSURE,k-Z11_DELAY,&s->pressure_m);
        if(err)return stop(s,err);
        s->gap_m=s->range_m-s->pressure_m;
        if(fabs(s->gap_m)>.045)return stop(s,Z11_PAIR);
        const double measurement=.8*s->range_m+.2*s->pressure_m;
        const double innovation=measurement-s->predicted_m;
        if(!(fabs(innovation)<=(s->pairs?.09:.015)))return stop(s,Z11_TRANSIENT);
        s->residual_m=s->origin_sample-measurement;
        if(fabs(s->residual_m)>.055){
            if(s->consecutive<3)s->consecutive++;
        }else s->consecutive=0;
        if(s->consecutive==3||fabs(s->residual_m)>.15){
            if(!s->first_plus_one)s->first_plus_one=k+1u;
            if(s->mode==Z11_MONITOR)return stop(s,Z11_CONFLICT);
        }
        /* Both readings refer to the same earlier frame. Advance the
         * correction from capture to this frame, never to a future frame. */
        s->speed+=.16*innovation/.04;
        s->position=s->predicted_m+.68*innovation+.005*(double)Z11_DELAY*s->speed;
        s->pairs++;
    }
    if(!(fabs(s->position)<=2.&&fabs(s->speed)<=2.))return stop(s,Z11_BOUNDS);
    s->next++;
    return Z11_OK;
}
