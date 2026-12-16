/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "transport12.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t reference(const uint8_t *p,size_t n)
{
    uint32_t v=UINT32_MAX;
    for(size_t i=0;i<n;i++){
        v^=p[i];
        for(unsigned k=0;k<8;k++)v=(v>>1)^((v&1u)?UINT32_C(0x82f63b78):0u);
    }
    return ~v;
}
static void repair(N12Packet *v)
{
    uint32_t crc=reference(v->b,N12_BYTES-4);
    for(unsigned j=0;j<4;j++)v->b[N12_BYTES-4+j]=(uint8_t)(crc>>(24u-8u*j));
}
static M11Offer proposal(void)
{
    M11Offer a={.density=1.225,.speed=21.};
    a.nav.q[0]=1.;
    for(unsigned i=0;i<3;i++){
        a.nav.p[i]=.2*(double)i;
        a.nav.v[i]=.03*(double)i;
        a.nav.omega[i]=-.01*(double)i;
    }
    for(unsigned i=0;i<6;i++){
        a.command.thrust[i]=3900.+(double)i;
        a.command.tilt[i]=.01*(double)i;
    }
    for(unsigned i=0;i<4;i++)a.command.surface[i]=-.005*(double)i;
    return a;
}
static void check_wire(void)
{
    N12Inbox rx;
    M11Offer p=proposal();
    N12Packet valid,copy;
    N12Origin o={0x10203040u,200,1003200,1,0};
    const uint8_t bytes[]={0x4f,0x54,0x31,0x32,1,1,0,0,0x10,0x20,0x30,0x40,0,0,0,200};
    assert(n12_crc32c((const uint8_t *)"123456789",9)==UINT32_C(0xe3069283));
    assert(n12_pack(&o,&p,&valid));
    assert(!memcmp(bytes,valid.b,sizeof bytes));
    assert(valid.b[68]==0x3f && valid.b[69]==0xf0); /* q0 = 1 */
    for(unsigned i=0;i<=N12_BYTES;i++)assert(reference(valid.b,i)==n12_crc32c(valid.b,i));
    assert(n12_open(&rx,o.epoch,o.frame));
    for(unsigned i=0;i<N12_BYTES*8;i++){
        copy=valid;
        copy.b[i/8]^=(uint8_t)(1u<<(i%8u));
        assert(n12_receive(&rx,1,0,1003400,copy.b,N12_BYTES)==N12_CRC);
    }
    for(unsigned i=0;i<N12_BYTES;i++)
        assert(n12_receive(&rx,1,0,1003400,valid.b,i)==N12_ARGUMENT);
    assert(n12_receive(&rx,1,0,1003400,valid.b,N12_BYTES+1)==N12_ARGUMENT);
    assert(n12_receive(&rx,1,0,1003400,NULL,N12_BYTES)==N12_ARGUMENT);
    for(unsigned k=0;k<N12_VALUES;k++){
        for(unsigned format=0;format<4;format++){
            copy=valid;
            uint8_t *d=copy.b+N12_HEADER+k*8;
            memset(d,0,8);
            d[0]=format&1u?0xff:0x7f; d[1]=0xf0; d[7]=(uint8_t)(format>>1);
            repair(&copy);
            assert(n12_receive(&rx,1,0,1003400,copy.b,N12_BYTES)==N12_RANGE);
        }
    }
    const unsigned reject[]={N12_FORMAT,N12_FORMAT,N12_FORMAT,N12_FORMAT,N12_FORMAT,
        N12_SOURCE,N12_SOURCE,N12_FORMAT,N12_EPOCH,N12_EPOCH,N12_EPOCH,N12_EPOCH,
        N12_FRAME,N12_FRAME,N12_FRAME,N12_FRAME,N12_TIME,N12_TIME,N12_TIME,N12_TIME};
    for(unsigned j=0;j<N12_HEADER;j++){
        copy=valid; copy.b[j]^=0x80; repair(&copy);
        assert(n12_receive(&rx,1,0,1003400,copy.b,N12_BYTES)==reject[j]);
    }
    assert(!rx.path_seen[0]&&!rx.path_seen[1]&&!rx.conflict);
    assert(n12_receive(&rx,1,0,1003199,valid.b,N12_BYTES)==N12_TIME);
    assert(n12_receive(&rx,1,0,1003401,valid.b,N12_BYTES)==N12_TIME);
    assert(n12_receive(&rx,1,0,UINT32_MAX,valid.b,N12_BYTES)==N12_TIME);
    assert(n12_receive(&rx,1,0,1003400,valid.b,N12_BYTES)==N12_OK);
    assert(n12_receive(&rx,1,0,1003400,valid.b,N12_BYTES)==N12_REPEATED);
    assert(n12_pack(&o,&rx.offers[1],&copy)&&!memcmp(copy.b,valid.b,N12_BYTES));
    assert(m11_commands_equal(&rx.offers[1].command,&p.command));
    o.release_us=1003300;
    assert(n12_pack(&o,&p,&copy));
    assert(n12_receive(&rx,1,0,1003500,copy.b,N12_BYTES)==N12_TIME);
    assert(n12_receive(&rx,1,1,1003499,copy.b,N12_BYTES)==N12_SOURCE);
    o.release_us=1003500; assert(!n12_pack(&o,&p,&copy));
    o.release_us=1003199; assert(!n12_pack(&o,&p,&copy));
    o.release_us=1003200; p.speed=NAN; assert(!n12_pack(&o,&p,&copy));
    p=proposal(); p.command.thrust[1]=7001.; assert(!n12_pack(&o,&p,&copy));
    assert(!n12_open(&rx,0,0) && !n12_open(&rx,1,M11_FRAMES));
}
static void voting(void)
{
    N12Inbox rx;
    M11Receipt result;
    M11Offer p=proposal();
    N12Packet d;
    assert(n12_open(&rx,10,0));
    for(unsigned l=0;l<3;l++){
        for(unsigned j=0;j<2;j++){
            N12Origin o={10,0,3200,l,j};
            assert(n12_pack(&o,&p,&d));
            assert(n12_receive(&rx,l,j,3350,d.b,N12_BYTES)==N12_OK);
        }
        if(!l)assert(!n12_decide(&rx,&result));
        if(l==1)assert(n12_decide(&rx,&result)&&result.ballot.votes==3u);
    }
    assert(n12_decide(&rx,&result)&&result.ballot.votes==7u);
    p.command.thrust[0]+=1.;
    N12Origin o={10,0,3200,1,1};
    assert(n12_pack(&o,&p,&d));
    assert(n12_receive(&rx,1,1,3350,d.b,N12_BYTES)==N12_CONFLICT);
    assert(n12_receive(&rx,1,1,3350,d.b,N12_BYTES)==N12_CONFLICT);
    assert(n12_decide(&rx,&result)&&result.ballot.votes==5u&&result.ballot.selected==0u);
    M11Offer trio[3]={p,p,p};
    trio[1].nav.p[0]=1.;
    assert(m11_pick(trio,7,&result.ballot)&&result.ballot.votes==5u);
    trio[2].command.thrust[1]+=251.;
    assert(!m11_pick(trio,7,&result.ballot));
    assert(!m11_pick(trio,8,&result.ballot));
    assert(!m11_pick(NULL,3,&result.ballot));
    assert(!m11_pick(trio,1,&result.ballot));
    assert(!n12_decide(NULL,&result));
}
/* Non-transitive agreement is possible at a limit. A good pair alone
 * does not justify choosing an end of the chain over its shared member. */
static void chain_and_quaternions(void)
{
    M11Offer p=proposal();
    M11Ballot vote;
    for(unsigned center=0;center<3;center++)for(unsigned dir=1;dir<=2;dir++){
        unsigned left=(center+dir)%3u,right=(center+3u-dir)%3u;
        M11Offer trio[3]={p,p,p};
        trio[left].command.thrust[1]-=175.;
        trio[right].command.thrust[1]+=210.;
        assert(m11_pick(trio,7,&vote));
        assert(vote.pairs==2&&vote.observed==7&&vote.selected==center);
        assert(vote.votes==((1u<<left)|(1u<<center)));
        trio[left]=p;
        trio[right]=p;
        trio[left].nav.p[0]=-.25;
        trio[right].nav.p[0]=.25;
        assert(m11_pick(trio,7,&vote)&&vote.pairs==2&&vote.selected==center);
        assert((vote.votes&(1u<<center))&&vote.votes!=7);
    }
    M11Offer pair[3]={p,p,p};
    pair[0].nav.q[0]=-.9996;
    pair[1].nav.q[0]=.9996;
    assert(m11_pick(pair,3,&vote)); /* opposite signs, same attitude */
    pair[0].nav.q[0]=1.0004;
    pair[1].nav.q[0]=1.0004*cos(.03);
    pair[1].nav.q[1]=1.0004*sin(.03);
    assert(!m11_pick(pair,3,&vote)); /* norm error must not hide the angle */
    pair[0].nav.q[0]=DBL_MAX;
    assert(!m11_offer_valid(pair));
}
int main(void)
{
    check_wire();
    voting();
    chain_and_quaternions();
    puts("272 bytes, 2176 single-bit errors, 124 nonfinite values, timing and quorum checks passed");
    return 0;
}
