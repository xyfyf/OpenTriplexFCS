/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "epoch11.h"
#include <limits.h>
#include <string.h>
_Static_assert(UINT_MAX==UINT32_MAX,"32-bit epoch");
static void put(uint8_t *p,unsigned value)
{
    for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(value>>(24u-i*8u));
}
static void make(uint8_t out[E11_BYTES],unsigned owner,unsigned profile,unsigned epoch)
{
    put(out,0x45313101u);
    put(out+4,owner);
    put(out+8,profile);
    put(out+12,epoch);
    put(out+16,~epoch);
    unsigned crc=UINT_MAX;
    for(unsigned j=0;j<E11_BYTES-4u;j++){
        crc^=out[j];
        for(unsigned k=0;k<8;k++)crc=(crc>>1)^((crc&1u)?0xedb88320u:0u);
    }
    put(out+20,~crc);
}
unsigned e11_reserve(P11Plan *p,E11Bank *s,unsigned owner,unsigned floor_epoch,
                     unsigned bytes,E11Advance advance,void *context)
{
    if(!p||p->epoch||p->previous_epoch||!p->profile||!s||!owner||floor_epoch==UINT_MAX||
       bytes>E11_BYTES||!advance||!context||p->warm_restart!=(floor_epoch!=0u))
        return E11_ARGUMENT;
    uint8_t expected[E11_BYTES];
    if(floor_epoch){
        make(expected,owner,p->profile,floor_epoch);
        /* Never fall back to an older record if the current record is lost. */
        if(memcmp(s->bytes[floor_epoch&1u],expected,E11_BYTES))return E11_STALE;
    }else{
        const E11Bank blank={0};
        if(memcmp(s->bytes,blank.bytes,sizeof s->bytes))return E11_STALE;
    }
    unsigned next=floor_epoch+1u;
    uint8_t *target=s->bytes[next&1u];
    make(expected,owner,p->profile,next);
    /* A complete next record coupled with an older counter is ambiguous:
     * interrupted reservation or counter rollback. Consume this generation
     * but do not publish it. A later boot needs another generation. */
    bool ambiguous=memcmp(target,expected,E11_BYTES)==0;
    memcpy(target,expected,bytes);
    if(bytes!=E11_BYTES||memcmp(target,expected,E11_BYTES))return E11_TORN;
    unsigned observed=0;
    if(!advance(context,floor_epoch,next,&observed)||observed!=next)return E11_ADVANCE;
    if(memcmp(target,expected,E11_BYTES))return E11_READBACK;
    if(ambiguous)return E11_SKIPPED;
    p->epoch=next;
    p->previous_epoch=floor_epoch;
    return E11_OK;
}
