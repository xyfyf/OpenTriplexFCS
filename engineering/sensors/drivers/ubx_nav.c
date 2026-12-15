#include "bus.h"
/* UART byte stream. This parser accepts only UBX-NAV-PVT length 92.
   It does not change receiver configuration or interpret UTC as local time. */
static uint32_t little32(const uint8_t *p)
{
    return le16u(p)|(le16u(p+2)<<16);
}
static int32_t signed32(const uint8_t *p)
{
    uint32_t n=little32(p);
    return n<=INT32_MAX?(int32_t)n:-1-(int32_t)(UINT32_MAX-n);
}
static void add(Ubx *u,uint8_t v)
{
    u->a=(uint8_t)(u->a+v);
    u->b=(uint8_t)(u->b+u->a);
}
static SResult accept(Ubx *u,uint32_t now)
{
    const uint8_t *p=u->payload;
    if((p[20]!=3 && p[20]!=4) || !(p[21]&1u) || (p[78]&1u)) {
        u->have=false;
        return S_NOFIX;
    }
    NavPvt nav;
    nav.fix=p[20]; nav.sv=p[23];
    nav.local_us=now; nav.tow_ms=little32(p);
    nav.lon_e7=signed32(p+24); nav.lat_e7=signed32(p+28);
    nav.msl_mm=signed32(p+36);
    nav.hacc_mm=little32(p+40); nav.vacc_mm=little32(p+44);
    for(unsigned j=0;j<3;j++) nav.vel_mm_s[j]=signed32(p+48+4*j);
    if(nav.lon_e7 < -1800000000 || nav.lon_e7>1800000000 ||
       nav.lat_e7 < -900000000 || nav.lat_e7>900000000 || nav.tow_ms>=604800000u)
        return S_BAD;
    if(u->have) {
        uint32_t delta=(nav.tow_ms+604800000u-u->last.tow_ms)%604800000u;
        if(!delta || delta>302400000u) return S_STALE;
    }
    u->last=nav; u->have=true; u->good++;
    return S_OK;
}
SResult ubx_push(Ubx *u,uint8_t x,uint32_t now)
{
    if(u->phase && now-u->last_byte_us>100000u) { u->phase=0; u->discarded++; }
    u->last_byte_us=now;
    switch(u->phase) {
    case 0:
        if(x==0xb5) u->phase=1;
        break;
    case 1:
        if(x==0x62) {
            u->phase=2; u->pos=0; u->a=0; u->b=0;
        } else if(x!=0xb5) u->phase=0;
        break;
    case 2:
        add(u,x); u->hdr[u->pos++]=x;
        if(u->pos==4) {
            if(u->hdr[0]!=1 || u->hdr[1]!=7 || le16u(u->hdr+2)!=92) {
                u->discarded++; u->phase=0;
                return S_BAD;
            }
            u->phase=3; u->pos=0;
        }
        break;
    case 3:
        add(u,x); u->payload[u->pos++]=x;
        if(u->pos==92) u->phase=4;
        break;
    case 4:
        u->received_a=x; u->phase=5;
        break;
    case 5:
        u->phase=0;
        if(u->received_a==u->a && x==u->b) return accept(u,now);
        u->bad++;
        if(x==0xb5) u->phase=1;
        return S_CHECKSUM;
    default: u->phase=0; return S_BAD;
    }
    return S_WAIT;
}
bool ubx_valid(const Ubx *u,uint32_t now)
{
    return u->have && now-u->last.local_us<=500000u;
}
