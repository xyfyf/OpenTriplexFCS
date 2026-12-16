/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "triplex10.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Assertions required
#endif

static Z11Input input(unsigned k)
{
    Z11Input x={.surveyed=true};
    if(k%Z11_CYCLE==1)assert(z11_pack(Z11_RANGE,k-1,3000,1000000,&x.range));
    if(k%Z11_CYCLE==Z11_DELAY)
        assert(z11_pack(Z11_PRESSURE,k-Z11_DELAY,10128896,10132500,&x.pressure));
    return x;
}
static void bits(void)
{
    /* All one-bit substitutions including the CRC field. */
    for(unsigned which=0;which<2;which++)for(unsigned bit=0;bit<Z11_BYTES*8;bit++){
        Z11Observer s;
        assert(z11_reset(&s,Z11_LOCK));
        unsigned end=which?3u:1u;
        for(unsigned k=0;k<=end;k++){
            Z11Input x=input(k);
            if(k==end){
                Z11Packet *p=which?&x.pressure:&x.range;
                p->data[bit/8u]^=(uint8_t)(1u<<(bit%8));
            }
            unsigned err=z11_update(&s,k,&x,0.);
            assert(err==(k==end?Z11_INTEGRITY:Z11_OK));
        }
        Z11Input clean=input(end);
        assert(z11_update(&s,end,&clean,0.)==Z11_INTEGRITY&&!s.pairs);
    }
}
static T10Run rig;
static void latch(void)
{
    for(unsigned fault=0;fault<6;fault++){
        assert(t10_init(&rig));
        for(unsigned k=0;k<=10;k++){
            T10Input in={.frame=k,.backup_faults=3};
            V11Pair w=v11_instruments(k,rig.plant.body.p[2],rig.plant.body.v[2]);
            Z11Input pad=input(k);
            if(k<10){
                assert(!t11_pad_step(&rig,&in,&w,&pad,Z11_LOCK));
                assert(rig.last.pad_lock&&rig.last.conditioned_down==7);
                continue;
            }
            unsigned mode=Z11_LOCK;
            T10Plant before;
            memcpy(&before,&rig.plant,sizeof before);
            if(fault==0)mode=Z11_MONITOR;
            if(fault==1)in.backup_faults=0;
            if(fault==2)pad.surveyed=false;
            if(fault==3)in.request_transition=true;
            unsigned status=fault==4?t11_step(&rig,&in,&w):
                t11_pad_step(&rig,&in,&w,fault==5?NULL:&pad,mode);
            assert(status==T11_PAD&&rig.last.pad_fault);
            assert(t11_pad_step(&rig,&in,&w,&pad,Z11_LOCK)==T11_PAD&&rig.sink.committed==k);
            assert(!memcmp(&before,&rig.plant,sizeof before));
        }
    }
}
int main(void)
{
    bits();
    latch();
    Z11Observer obs;
    Z11Input p=input(0);
    assert(!z11_pack(0,0,0,0,&p.range)&&!z11_pack(1,1,0,0,&p.range));
    assert(!z11_reset(&obs,123)&&!z11_reset(NULL,1));
    assert(z11_update(&obs,0,&p,0.)==Z11_ORDER);
    assert(z11_reset(&obs,1)&&z11_update(&obs,0,&p,NAN)==Z11_REFERENCE);
    assert(z11_reset(&obs,1)&&z11_update(&obs,1,&p,0.)==Z11_ORDER);
    assert(z11_reset(&obs,2)&&!z11_update(&obs,0,&p,0.));
    assert(z11_pack(1,0,3200,910000,&p.range)&&z11_update(&obs,1,&p,0.)==Z11_GEOMETRY);
    assert(z11_reset(&obs,2)&&z11_update(&obs,0,&p,0.)==Z11_ORDER);
    for(unsigned k=0;k<4;k++){
        if(!k)assert(z11_reset(&obs,1));
        p=input(k);
        if(k==1)assert(z11_pack(1,0,2950,1000000,&p.range));
        if(k==3)assert(z11_pack(2,0,10128956,10132500,&p.pressure));
        assert(z11_update(&obs,k,&p,0.)==(k==3?Z11_TRANSIENT:Z11_OK));
    }
    puts("PASS local pad observer: 320 corruptions, projection, startup, mode and source latching.");
    return 0;
}
