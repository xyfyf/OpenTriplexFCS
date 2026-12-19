/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "transport12.h"
#include <float.h>
#include <limits.h>
#include <string.h>

static_assert(CHAR_BIT==8 && sizeof(double)==8 && DBL_MANT_DIG==53 &&
               DBL_MAX_EXP==1024 && FLT_RADIX==2,"binary64 transport required");
static_assert(N12_BYTES==272 && static_cast<unsigned>(M11_FRAMES)*N12_PERIOD_US<INT_MAX,"wire layout");

/* Reflected Castagnoli polynomial 0x82f63b78, eight shifts per byte.
 * The bit-by-bit calculation in test_transport12.cpp is kept independent. */
static const uint32_t crc_table[256]={
    0x00000000u,0xf26b8303u,0xe13b70f7u,0x1350f3f4u,0xc79a971fu,0x35f1141cu,0x26a1e7e8u,0xd4ca64ebu,
    0x8ad958cfu,0x78b2dbccu,0x6be22838u,0x9989ab3bu,0x4d43cfd0u,0xbf284cd3u,0xac78bf27u,0x5e133c24u,
    0x105ec76fu,0xe235446cu,0xf165b798u,0x030e349bu,0xd7c45070u,0x25afd373u,0x36ff2087u,0xc494a384u,
    0x9a879fa0u,0x68ec1ca3u,0x7bbcef57u,0x89d76c54u,0x5d1d08bfu,0xaf768bbcu,0xbc267848u,0x4e4dfb4bu,
    0x20bd8edeu,0xd2d60dddu,0xc186fe29u,0x33ed7d2au,0xe72719c1u,0x154c9ac2u,0x061c6936u,0xf477ea35u,
    0xaa64d611u,0x580f5512u,0x4b5fa6e6u,0xb93425e5u,0x6dfe410eu,0x9f95c20du,0x8cc531f9u,0x7eaeb2fau,
    0x30e349b1u,0xc288cab2u,0xd1d83946u,0x23b3ba45u,0xf779deaeu,0x05125dadu,0x1642ae59u,0xe4292d5au,
    0xba3a117eu,0x4851927du,0x5b016189u,0xa96ae28au,0x7da08661u,0x8fcb0562u,0x9c9bf696u,0x6ef07595u,
    0x417b1dbcu,0xb3109ebfu,0xa0406d4bu,0x522bee48u,0x86e18aa3u,0x748a09a0u,0x67dafa54u,0x95b17957u,
    0xcba24573u,0x39c9c670u,0x2a993584u,0xd8f2b687u,0x0c38d26cu,0xfe53516fu,0xed03a29bu,0x1f682198u,
    0x5125dad3u,0xa34e59d0u,0xb01eaa24u,0x42752927u,0x96bf4dccu,0x64d4cecfu,0x77843d3bu,0x85efbe38u,
    0xdbfc821cu,0x2997011fu,0x3ac7f2ebu,0xc8ac71e8u,0x1c661503u,0xee0d9600u,0xfd5d65f4u,0x0f36e6f7u,
    0x61c69362u,0x93ad1061u,0x80fde395u,0x72966096u,0xa65c047du,0x5437877eu,0x4767748au,0xb50cf789u,
    0xeb1fcbadu,0x197448aeu,0x0a24bb5au,0xf84f3859u,0x2c855cb2u,0xdeeedfb1u,0xcdbe2c45u,0x3fd5af46u,
    0x7198540du,0x83f3d70eu,0x90a324fau,0x62c8a7f9u,0xb602c312u,0x44694011u,0x5739b3e5u,0xa55230e6u,
    0xfb410cc2u,0x092a8fc1u,0x1a7a7c35u,0xe811ff36u,0x3cdb9bddu,0xceb018deu,0xdde0eb2au,0x2f8b6829u,
    0x82f63b78u,0x709db87bu,0x63cd4b8fu,0x91a6c88cu,0x456cac67u,0xb7072f64u,0xa457dc90u,0x563c5f93u,
    0x082f63b7u,0xfa44e0b4u,0xe9141340u,0x1b7f9043u,0xcfb5f4a8u,0x3dde77abu,0x2e8e845fu,0xdce5075cu,
    0x92a8fc17u,0x60c37f14u,0x73938ce0u,0x81f80fe3u,0x55326b08u,0xa759e80bu,0xb4091bffu,0x466298fcu,
    0x1871a4d8u,0xea1a27dbu,0xf94ad42fu,0x0b21572cu,0xdfeb33c7u,0x2d80b0c4u,0x3ed04330u,0xccbbc033u,
    0xa24bb5a6u,0x502036a5u,0x4370c551u,0xb11b4652u,0x65d122b9u,0x97baa1bau,0x84ea524eu,0x7681d14du,
    0x2892ed69u,0xdaf96e6au,0xc9a99d9eu,0x3bc21e9du,0xef087a76u,0x1d63f975u,0x0e330a81u,0xfc588982u,
    0xb21572c9u,0x407ef1cau,0x532e023eu,0xa145813du,0x758fe5d6u,0x87e466d5u,0x94b49521u,0x66df1622u,
    0x38cc2a06u,0xcaa7a905u,0xd9f75af1u,0x2b9cd9f2u,0xff56bd19u,0x0d3d3e1au,0x1e6dcdeeu,0xec064eedu,
    0xc38d26c4u,0x31e6a5c7u,0x22b65633u,0xd0ddd530u,0x0417b1dbu,0xf67c32d8u,0xe52cc12cu,0x1747422fu,
    0x49547e0bu,0xbb3ffd08u,0xa86f0efcu,0x5a048dffu,0x8ecee914u,0x7ca56a17u,0x6ff599e3u,0x9d9e1ae0u,
    0xd3d3e1abu,0x21b862a8u,0x32e8915cu,0xc083125fu,0x144976b4u,0xe622f5b7u,0xf5720643u,0x07198540u,
    0x590ab964u,0xab613a67u,0xb831c993u,0x4a5a4a90u,0x9e902e7bu,0x6cfbad78u,0x7fab5e8cu,0x8dc0dd8fu,
    0xe330a81au,0x115b2b19u,0x020bd8edu,0xf0605beeu,0x24aa3f05u,0xd6c1bc06u,0xc5914ff2u,0x37faccf1u,
    0x69e9f0d5u,0x9b8273d6u,0x88d28022u,0x7ab90321u,0xae7367cau,0x5c18e4c9u,0x4f48173du,0xbd23943eu,
    0xf36e6f75u,0x0105ec76u,0x12551f82u,0xe03e9c81u,0x34f4f86au,0xc69f7b69u,0xd5cf889du,0x27a40b9eu,
    0x79b737bau,0x8bdcb4b9u,0x988c474du,0x6ae7c44eu,0xbe2da0a5u,0x4c4623a6u,0x5f16d052u,0xad7d5351u,
};

uint32_t n12_crc32c(const uint8_t *data,size_t count)
{
    if(!data && count)return 0;
    uint32_t crc=UINT32_MAX;
    for(size_t i=0;i<count;i++)crc=(crc>>8)^crc_table[(crc^data[i])&255u];
    return ~crc;
}

static void put32(uint8_t *d,uint32_t value)
{
    for(unsigned i=0;i<4;i++)d[i]=(uint8_t)(value>>(24u-8u*i));
}
static uint32_t get32(const uint8_t *s)
{
    uint32_t result=0;
    for(unsigned i=0;i<4;i++)result=(result<<8)|s[i];
    return result;
}
static uint8_t *put_vector(uint8_t *d,const double *a,unsigned n)
{
    for(unsigned i=0;i<n;i++){
        uint64_t bits;
        memcpy(&bits,&a[i],sizeof bits);
        for(unsigned j=0;j<8;j++)*d++=(uint8_t)(bits>>(56u-8u*j));
    }
    return d;
}
static const uint8_t *get_vector(const uint8_t *p,double *a,unsigned n)
{
    for(unsigned i=0;i<n;i++){
        uint64_t bits=0;
        for(unsigned j=0;j<8;j++)bits=(bits<<8)|*p++;
        memcpy(&a[i],&bits,sizeof bits);
    }
    return p;
}

static void encode_body(uint8_t *d,const M11Offer *a)
{
    d=put_vector(d,a->nav.p,3);
    d=put_vector(d,a->nav.v,3);
    d=put_vector(d,a->nav.q,4);
    d=put_vector(d,a->nav.omega,3);
    d=put_vector(d,&a->density,1);
    d=put_vector(d,&a->speed,1);
    d=put_vector(d,a->command.thrust,6);
    d=put_vector(d,a->command.tilt,6);
    (void)put_vector(d,a->command.surface,4);
}

static bool decode_body(const uint8_t *p,M11Offer *a)
{
    /* Reject all IEEE infinities and NaNs, including signaling encodings,
     * before converting untrusted wire representations to floating point. */
    for(unsigned i=0;i<N12_VALUES;i++)
        if((get32(p+i*8u)&0x7ff00000u)==0x7ff00000u)return false;
    p=get_vector(p,a->nav.p,3);
    p=get_vector(p,a->nav.v,3);
    p=get_vector(p,a->nav.q,4);
    p=get_vector(p,a->nav.omega,3);
    p=get_vector(p,&a->density,1);
    p=get_vector(p,&a->speed,1);
    p=get_vector(p,a->command.thrust,6);
    p=get_vector(p,a->command.tilt,6);
    (void)get_vector(p,a->command.surface,4);
    return m11_offer_valid(a);
}

static bool release_valid(uint32_t frame,uint32_t when)
{
    if(frame>=M11_FRAMES)return false;
    uint32_t start=frame*N12_PERIOD_US;
    return when>=start+N12_RELEASE_US && when<start+N12_DEADLINE_US;
}

bool n12_pack(const N12Origin *s,const M11Offer *offer,N12Packet *out)
{
    if(!s||!out||!s->epoch||s->source>=N12_LANES||s->path>=N12_PATHS||
       !release_valid(s->frame,s->release_us)||!m11_offer_valid(offer))return false;
    uint8_t *d=out->b;
    memcpy(d,"OT12",4);
    d[4]=1; d[5]=(uint8_t)s->source; d[6]=(uint8_t)s->path; d[7]=0;
    put32(d+8,s->epoch);
    put32(d+12,s->frame);
    put32(d+16,s->release_us);
    encode_body(d+N12_HEADER,offer);
    put32(d+N12_BYTES-4,n12_crc32c(d,N12_BYTES-4));
    return true;
}

bool n12_open(N12Inbox *rx,uint32_t epoch,uint32_t frame)
{
    if(!rx||!epoch||frame>=M11_FRAMES)return false;
    *rx=N12Inbox{.epoch=epoch,.frame=frame};
    return true;
}

unsigned n12_receive(N12Inbox *rx,unsigned source,unsigned path,uint32_t arrival_us,
                     const uint8_t *p,size_t n)
{
    if(!rx||!rx->epoch||rx->frame>=M11_FRAMES||!p||n!=N12_BYTES||
       source>=N12_LANES||path>=N12_PATHS)return N12_ARGUMENT;
    if(get32(p+n-4)!=n12_crc32c(p,n-4))return N12_CRC;
    if(memcmp(p,"OT12",4)||p[4]!=1||p[7])return N12_FORMAT;
    if(p[5]!=source||p[6]!=path)return N12_SOURCE;
    if(get32(p+8)!=rx->epoch)return N12_EPOCH;
    if(get32(p+12)!=rx->frame)return N12_FRAME;
    uint32_t release=get32(p+16);
    if(!release_valid(rx->frame,release)||arrival_us<release||arrival_us-release>N12_AGE_US||
       arrival_us>=rx->frame*N12_PERIOD_US+N12_DEADLINE_US)return N12_TIME;
    M11Offer decoded;
    if(!decode_body(p+N12_HEADER,&decoded))return N12_RANGE;
    unsigned bit=1u<<source;
    if(rx->conflict&bit)return N12_CONFLICT;
    if((rx->path_seen[0]|rx->path_seen[1])&bit){
        /* Two CRC-valid bodies from a source may disagree even on a
         * single path. Exclude the source for the rest of this frame. */
        uint8_t prior[N12_BODY];
        encode_body(prior,&rx->offers[source]);
        if(memcmp(prior,p+N12_HEADER,N12_BODY)){
            rx->conflict|=bit;
            return N12_CONFLICT;
        }
        if(rx->path_seen[path]&bit)return N12_REPEATED;
    }
    rx->offers[source]=decoded;
    rx->path_seen[path]|=bit;
    return N12_OK;
}

bool n12_decide(const N12Inbox *rx,M11Receipt *result)
{
    if(!rx||!result||!rx->epoch||rx->frame>=M11_FRAMES)return false;
    unsigned distinct=(rx->path_seen[0]|rx->path_seen[1])&~rx->conflict;
    M11Ballot b;
    if(!m11_pick(rx->offers,distinct,&b))return false;
    result->ballot=b;
    result->delivered=rx->offers[b.selected].command;
    return true;
}
