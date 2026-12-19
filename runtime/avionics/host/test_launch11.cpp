/* SPDX-License-Identifier: GPL-3.0-or-later
 * One process per simulated startup. In this service double the switch to
 * NORMAL dispatches the application before returning to the initializer. */
#include "launch11.h"
#include "binding11.h"
#include <assert.h>
#include <inttypes.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#if !defined(P11_HOST) || defined(NDEBUG)
#error Host-only launch test requires assertions
#endif

static P11Images images;
static E11Bank bank;
static P11Launch request;
static unsigned physical,calls,phase,taps,frame,diagnostics,stops,hm,starts;
static int64_t first;
static void (*process)(void);
static const char *mode;
static bool warm,inject;
#define CASE(x) (!strcmp(mode,x))

static bool advance(void *ctx,unsigned expected,unsigned next,unsigned *seen)
{
    assert(ctx==&physical&&physical==expected&&next==expected+1u);
    if(inject){
        calls++;
        assert(p11_boot_review().status==P11_BOOT_BUSY);
        assert(p11_launch(&request,&images)==P11_BOOT_REPEAT);
        if(CASE("counter_offline"))return false;
    }
    physical=next;
    if(inject&&CASE("power_cut"))return false;
    *seen=physical;
    if(inject&&CASE("readback"))bank.bytes[next&1u][2]^=1;
    return true;
}
static int64_t due(void){return first+(int64_t)frame*L11_PERIOD_NS;}
static int64_t at(unsigned index)
{
    static const int64_t offsets[]={100000,180000,1210000,1400000,1440000};
    assert(index<5);
    return due()+offsets[index]+(CASE("late_dispatch")?L11_PERIOD_NS:0);
}
static bool witness(P11Stamp *s)
{
    unsigned point=taps++%5u;
    *s=P11Stamp{physical,frame,point,2,at(point)};
    if(CASE("witness_old"))s->epoch--;
    if(CASE("post")&&frame==1&&point==P11_AFTER)s->ns+=3000000;
    return true;
}
void GET_PARTITION_STATUS(PARTITION_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    assert(physical==p11_boot_review().epoch);
    p->PERIOD=L11_PERIOD_NS/P11_TICK_NS;
    p->DURATION=4000000/P11_TICK_NS;
    p->OPERATING_MODE=(warm!=CASE("os_mode"))?WARM_START:COLD_START;
    *rc=NO_ERROR;
}
void CREATE_SAMPLING_PORT(NAME_TYPE name,MESSAGE_SIZE_TYPE size,PORT_DIRECTION_TYPE d,
                          SYSTEM_TIME_TYPE refresh,SAMPLING_PORT_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(!strcmp(name,d==DESTINATION?"T11_SIL_IN":"T11_SIL_REVIEW"));
    assert(size==48&&refresh==L11_MAX_AGE_NS/P11_TICK_NS);
    *id=(SAMPLING_PORT_ID_TYPE)(d==DESTINATION?101:102);
    *rc=CASE("port")?INVALID_MODE:NO_ERROR;
}
void GET_SAMPLING_PORT_STATUS(SAMPLING_PORT_ID_TYPE id,SAMPLING_PORT_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    p->MAX_MESSAGE_SIZE=48;
    p->REFRESH_PERIOD=L11_MAX_AGE_NS/P11_TICK_NS;
    p->PORT_DIRECTION=id==101?DESTINATION:SOURCE;
    *rc=NO_ERROR;
}
void CREATE_PROCESS(PROCESS_ATTRIBUTE_TYPE *a,PROCESS_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(a->PERIOD==L11_PERIOD_NS/P11_TICK_NS&&a->TIME_CAPACITY==L11_FINISH_NS/P11_TICK_NS);
    assert(a->BASE_PRIORITY==P11_PRIORITY&&a->STACK_SIZE==P11_STACK_UNITS);
    process=a->ENTRY_POINT;
    *id=11;
    *rc=NO_ERROR;
}
void START(PROCESS_ID_TYPE id,RETURN_CODE_TYPE *rc)
{
    assert(id==11&&process);
    starts++;
    *rc=NO_ERROR;
}
void SET_PARTITION_MODE(OPERATING_MODE_TYPE m,RETURN_CODE_TYPE *rc)
{
    assert(m==NORMAL&&starts==1&&p11_review().status==P11_READY);
    if(CASE("set_mode")){*rc=INVALID_MODE;return;}
    assert(p11_boot_review().status==P11_BOOT_BUSY&&p11_boot_review().epoch==physical);
    process();
    assert(stops==1);
    *rc=NO_ERROR;
}
void GET_TIME(SYSTEM_TIME_TYPE *t,RETURN_CODE_TYPE *rc)
{
    *t=at(phase++%4u)/P11_TICK_NS;
    *rc=NO_ERROR;
}
void READ_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE buf,MESSAGE_SIZE_TYPE *n,
                           VALIDITY_TYPE *v,RETURN_CODE_TYPE *rc)
{
    L11Sample s={.type=L11_INPUT,.epoch=physical,.frame=frame,.profile=request.profile,
                 .timestamp_ns=(uint64_t)(due()-100000)};
    if(CASE("stale_input"))s.epoch--;
    assert(id==101&&l11_encode(&s,static_cast<uint8_t *>(buf)));
    *n=L11_SIZE;
    *v=VALID;
    *rc=NO_ERROR;
}
void WRITE_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE buf,MESSAGE_SIZE_TYPE n,
                            RETURN_CODE_TYPE *rc)
{
    L11Sample d;
    assert(id==102&&n==48&&frame==diagnostics);
    assert(!l11_decode(static_cast<const uint8_t *>(buf),48,L11_PREPARED,physical,frame,request.profile,(uint64_t)at(P11_BEFORE),&d));
    diagnostics++;
    *rc=NO_ERROR;
}
void PERIODIC_WAIT(RETURN_CODE_TYPE *rc){frame++;*rc=NO_ERROR;}
void RAISE_APPLICATION_ERROR(ERROR_CODE_TYPE code,MESSAGE_ADDR_TYPE msg,MESSAGE_SIZE_TYPE n,RETURN_CODE_TYPE *rc)
{
    assert(code==P11_HM_CODE&&n==8&&((uint8_t *)msg)[3]==p11_review().status);
    hm++;
    *rc=NO_ERROR;
}
void STOP_SELF(void){stops++;}

int main(int argc,char **argv)
{
    if(argc!=2)return 2;
    mode=argv[1];
    if(strncmp(mode,"slot",4)==0){
        if(strlen(mode)!=6||strspn(mode+4,"0123456789")!=2)return 2;
        request.slot=(unsigned)(mode[4]-'0')*10u+(unsigned)(mode[5]-'0');
    }else{
        const char *const cases[]={"warm","cold","tilt","mission","zero_frames","too_long","profile",
            "no_owner","no_witness","no_storage","no_advance","wrong_start","overflow","end_counter",
            "wrong_release","early_release","misaligned","journal_bad","other_owner","other_profile",
            "ambiguous","counter_offline","power_cut","readback","os_mode","port","set_mode",
            "late_dispatch","witness_old","stale_input","post","null_request","null_images","no_bank"};
        bool known=false;
        for(unsigned i=0;i<sizeof cases/sizeof cases[0];i++)if(CASE(cases[i]))known=true;
        if(!known)return 2;
        request.slot=19;
    }
    warm=!CASE("cold");
    request.owner=4000u+P11_FAMILY_ID;
    request.profile=CASE("tilt")||CASE("mission")?static_cast<unsigned>(P11_PROFILE_NOMINAL):
                    static_cast<unsigned>(P11_PROFILE_HOVER);
    request.frames=CASE("mission")?static_cast<unsigned>(M11_FRAMES):3u;
    request.major_origin_ns=INT64_C(7000000000);
    first=request.major_origin_ns+(int64_t)request.slot*5000000+500000;
    request.scheduled_release_ns=first;
    request.bank=&bank;
    request.store=&physical;
    request.advance=advance;
    request.witness=witness;
    request.warm=warm;
    if(warm){
        P11Plan init={.profile=request.profile};
        assert(!e11_reserve(&init,&bank,request.owner,0,E11_BYTES,advance,&physical));
    }
    request.counter=physical;
    if(CASE("ambiguous")){
        P11Plan next={.profile=request.profile,.warm_restart=true};
        assert(!e11_reserve(&next,&bank,request.owner,1,E11_BYTES,advance,&physical));
        physical=1; /* preserve the completed write, roll back the external counter */
    }
    if(CASE("zero_frames"))request.frames=0;
    if(CASE("too_long"))request.frames=M11_FRAMES+1;
    if(CASE("profile"))request.profile=999;
    if(CASE("no_owner"))request.owner=0;
    if(CASE("no_witness"))request.witness=NULL;
    if(CASE("no_storage"))request.store=NULL;
    if(CASE("no_advance"))request.advance=NULL;
    if(CASE("no_bank"))request.bank=NULL;
    if(CASE("wrong_start"))request.warm=false;
    if(CASE("end_counter"))request.counter=UINT_MAX;
    if(CASE("overflow"))request.major_origin_ns=INT64_MAX-INT64_MAX%P11_TICK_NS;
    if(CASE("wrong_release"))request.scheduled_release_ns+=5000000;
    if(CASE("early_release"))request.scheduled_release_ns-=1;
    if(CASE("misaligned"))request.major_origin_ns+=1;
    if(CASE("journal_bad"))bank.bytes[1][7]^=1;
    if(CASE("other_owner"))request.owner++;
    if(CASE("other_profile"))request.profile=P11_PROFILE_NOMINAL;
    E11Bank before=bank;
    inject=true;
    unsigned result=p11_launch(CASE("null_request")?NULL:&request,CASE("null_images")?NULL:&images);
    P11BootReview boot=p11_boot_review();
    P11Review r=p11_review();
    assert(p11_launch(&request,&images)==P11_BOOT_REPEAT&&p11_boot_review().status==result);
    assert(result==boot.status&&r.diagnostics==diagnostics&&calls<=1);
    if(result==P11_BOOT_ARGUMENT||result==P11_BOOT_SCHEDULE)
        assert(!memcmp(&bank,&before,sizeof bank)&&!calls);
    if(result==P11_BOOT_STARTED){
        assert(stops==1&&hm==(unsigned)(r.status!=P11_DONE));
        if(request.profile==P11_PROFILE_HOVER){
            assert(!s11_pending(&images.hover)&&s11_current(&images.hover)->sink.committed==r.committed);
        }else assert(!images.tilt.staged&&p11_live(&images.tilt)->next==r.committed);
    }else assert(!stops&&!hm&&!r.committed);
    printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%" PRId64 "\n",
           (unsigned)P11_FAMILY_ID,result,boot.reserve,boot.epoch,physical,calls,starts,
           r.status,r.cause,r.committed,diagnostics,r.checked,hm,r.failed_after_commit,boot.due_ns);
    return 0;
}
