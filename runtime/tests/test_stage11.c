/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "stage11.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Test assertions required
#endif
static S11Trial trial;
static T10Run saved;
static void data_integrity(void)
{
    L11Sample s={L11_INPUT,9,200,610,UINT64_C(0x103050607),{-5000,5000,-1,1000}};
    L11Sample out={0};
    uint8_t wire[L11_SIZE];
    assert(l11_encode(&s,wire));
    assert(l11_decode(wire,L11_SIZE,L11_INPUT,9,200,610,s.timestamp_ns+L11_MAX_AGE_NS,&out)==L11_OK);
    assert(!memcmp(out.field,s.field,sizeof s.field)&&out.timestamp_ns==s.timestamp_ns);
    memset(&out,0,sizeof out);
    for(unsigned n=0;n<8u*L11_SIZE;n++){
        unsigned j=n/8u;
        uint8_t mask=(uint8_t)(1u<<(n%8u));
        wire[j]^=mask;
        assert(l11_decode(wire,L11_SIZE,L11_INPUT,9,200,610,s.timestamp_ns,&out)==L11_CRC);
        assert(!out.epoch&&!out.frame);
        wire[j]^=mask;
    }
    for(unsigned n=0;n<L11_SIZE;n++)
        assert(l11_decode(wire,n,L11_INPUT,9,200,610,s.timestamp_ns,&out)==L11_LENGTH);
    assert(l11_decode(wire,L11_SIZE,L11_INPUT,9,200,610,s.timestamp_ns-1,&out)==L11_TIME);
    assert(l11_decode(wire,L11_SIZE,L11_INPUT,9,200,610,s.timestamp_ns+2000001,&out)==L11_TIME);
    assert(l11_decode(wire,L11_SIZE,L11_INPUT,9,200,611,s.timestamp_ns,&out)==L11_TYPE);
    assert(l11_decode(wire,L11_SIZE,L11_INPUT,10,200,610,s.timestamp_ns,&out)==L11_EPOCH);
    assert(l11_decode(wire,L11_SIZE,L11_INPUT,9,201,610,s.timestamp_ns,&out)==L11_SEQUENCE);
    assert(l11_decode(wire,L11_SIZE,L11_PREPARED,9,200,610,s.timestamp_ns,&out)==L11_TYPE);
    assert(!out.epoch&&!out.frame);
    s.field[0]=INT32_MIN;
    assert(!l11_encode(&s,wire));
    s.field[0]=0;
    s.field[3]=-1001;
    assert(!l11_encode(&s,wire));
}
int main(void)
{
    data_integrity();
    assert(!s11_start(&trial,0,610));
    assert(s11_start(&trial,9,610));
    for(unsigned k=0;k<410;k++){
        const T10Run *live=s11_current(&trial);
        assert(live&&live->sink.committed==k);
        memcpy(&saved,live,sizeof saved);
        V11Pair pair=v11_instruments(k,live->plant.body.p[2],live->plant.body.v[2]);
        T10Input u={.frame=k};
        if(k>=200){
            u.position_bias_mask=3;
            u.height_check_bias=1.;
            u.backup_faults=3;
        }
        assert(s11_prepare(&trial,&u,&pair));
        assert(!s11_prepare(&trial,&u,&pair));
        assert(!s11_commit(&trial,8,k)&&!s11_commit(&trial,9,k+1));
        assert(s11_pending(&trial)->sink.committed==k+1);
        assert(!memcmp(s11_current(&trial),&saved,sizeof saved));
        s11_abort(&trial);
        assert(!s11_pending(&trial)&&!s11_commit(&trial,9,k));
        assert(!memcmp(s11_current(&trial),&saved,sizeof saved));
        u.endpoint_fault=E10_SPLIT;
        assert(!s11_prepare(&trial,&u,&pair));
        assert(!memcmp(s11_current(&trial),&saved,sizeof saved));
        u.endpoint_fault=0;
        assert(s11_prepare(&trial,&u,&pair)&&s11_commit(&trial,9,k));
        assert(!s11_commit(&trial,9,k));
        if(k>=200)assert(s11_current(&trial)->last.conditioned_down==7);
    }
    printf("PASS 384 single-bit corruptions, 48 truncations, 410 staged rollbacks. "
           "Two-image SIL storage = %zu bytes.\n",sizeof trial);
    return 0;
}
