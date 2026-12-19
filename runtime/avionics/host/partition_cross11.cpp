/* SPDX-License-Identifier: GPL-3.0-or-later
 * Freestanding, scripted service calls for instruction emulation. This
 * harness runs the actual APEX-facing driver and a bounded counter app. */
#include "apex11.h"
#include "binding11.h"
#ifndef P11_HOST
#error Emulator fixture only
#endif

extern "C" {
uint32_t scenario,summary[14];
static unsigned k,phase,sent,hm,stops,error,live,pending;
static void (*entry)(void);
static const int64_t origin=INT64_C(7000000000);

static void require(bool condition){if(!condition)error++;}
static bool at(unsigned n){return k==1&&scenario==n;}
/* Inject the same five reentries with one clock (24..28) and two (29..33). */
static bool reenter(unsigned n){return at(n)||at(n+5u);}
void reset_model(void){scenario=0;}
void GET_PARTITION_STATUS(PARTITION_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    p->PERIOD=L11_PERIOD_NS/P11_TICK_NS;
    p->DURATION=(scenario==11?3000000:4000000)/P11_TICK_NS;
    p->OPERATING_MODE=scenario==1||scenario==2?WARM_START:COLD_START;
    *rc=NO_ERROR;
}
void CREATE_SAMPLING_PORT(NAME_TYPE name,MESSAGE_SIZE_TYPE n,PORT_DIRECTION_TYPE d,
                          SYSTEM_TIME_TYPE t,SAMPLING_PORT_ID_TYPE *id,RETURN_CODE_TYPE *r)
{
    require(name[0]=='T'&&n==48&&t==L11_MAX_AGE_NS/P11_TICK_NS);
    *id=(SAMPLING_PORT_ID_TYPE)(d==SOURCE?2:1);
    *r=NO_ERROR;
}
void GET_SAMPLING_PORT_STATUS(SAMPLING_PORT_ID_TYPE id,SAMPLING_PORT_STATUS_TYPE *p,RETURN_CODE_TYPE *r)
{
    p->MAX_MESSAGE_SIZE=48;
    p->PORT_DIRECTION=id==1?DESTINATION:SOURCE;
    p->REFRESH_PERIOD=L11_MAX_AGE_NS/P11_TICK_NS;
    *r=NO_ERROR;
}
void CREATE_PROCESS(PROCESS_ATTRIBUTE_TYPE *a,PROCESS_ID_TYPE *id,RETURN_CODE_TYPE *r)
{
    require(a->PERIOD==L11_PERIOD_NS/P11_TICK_NS&&a->TIME_CAPACITY==L11_FINISH_NS/P11_TICK_NS);
    require(a->STACK_SIZE==P11_STACK_UNITS&&a->BASE_PRIORITY==P11_PRIORITY&&a->DEADLINE==HARD);
    entry=a->ENTRY_POINT;
    *id=11;
    *r=NO_ERROR;
}
void START(PROCESS_ID_TYPE id,RETURN_CODE_TYPE *r){require(id==11);*r=NO_ERROR;}
void SET_PARTITION_MODE(OPERATING_MODE_TYPE mode,RETURN_CODE_TYPE *r){require(mode==NORMAL);*r=NO_ERROR;}
static int64_t due(void){return origin+(int64_t)k*L11_PERIOD_NS;}
void GET_TIME(SYSTEM_TIME_TYPE *t,RETURN_CODE_TYPE *r)
{
    const int32_t delays[4]={100000,200000,1200000,1500000};
    unsigned i=phase++%4u;
    int64_t offset=delays[i];
    if(at(4)&&!i)offset=-P11_TICK_NS;
    if(at(5)&&!i)offset=L11_START_NS+P11_TICK_NS;
    if(at(7)&&i==2)offset=L11_PREPARE_NS;
    if((at(8)||at(10))&&i==3)offset=L11_FINISH_NS;
    if(at(15)&&i==2)offset=0;
    /* All offsets including one tick align to the fixture time base. */
    if(at(16u+i)){*r=NO_ERROR;return;}
    *t=(origin/P11_TICK_NS)+(int64_t)k*(L11_PERIOD_NS/P11_TICK_NS)+offset/P11_TICK_NS;
    *r=NO_ERROR;
}
void READ_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE dst,MESSAGE_SIZE_TYPE *n,
                           VALIDITY_TYPE *v,RETURN_CODE_TYPE *r)
{
    require(id==1&&k==live&&!pending);
    L11Sample x={.type=L11_INPUT,.epoch=at(2)?11u:12u,.frame=at(14)?0u:k,
        .profile=610,.timestamp_ns=(uint64_t)due(),.field={500,-100,-70,25}};
    if(at(6))x.timestamp_ns-=1800001u;
    require(l11_encode(&x,static_cast<uint8_t *>(dst)));
    if(at(3))((uint8_t *)dst)[33]^=16;
    *n=L11_SIZE;
    *v=VALID;
    *r=NO_ERROR;
}
void WRITE_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE msg,MESSAGE_SIZE_TYPE n,
                            RETURN_CODE_TYPE *r)
{
    require(id==2&&n==48&&pending==live+1&&live==k);
    L11Sample x;
    require(l11_decode(static_cast<const uint8_t *>(msg),L11_SIZE,L11_PREPARED,12,k,610,(uint64_t)due()+1200000u,&x)==0);
    require(x.field[0]==(int32_t)pending&&x.field[1]==100);
    *r=at(13)?INVALID_MODE:NO_ERROR;
    if(*r==NO_ERROR)sent++;
    if(reenter(28))entry();
}
void PERIODIC_WAIT(RETURN_CODE_TYPE *r)
{
    require(live==k+1&&!pending);
    if(reenter(26))entry();
    *r=at(12)?TIMED_OUT:NO_ERROR;
    k++;
}
void RAISE_APPLICATION_ERROR(ERROR_CODE_TYPE code,MESSAGE_ADDR_TYPE msg,MESSAGE_SIZE_TYPE n,
                             RETURN_CODE_TYPE *r)
{
    require(!pending&&code==P11_HM_CODE&&n==8&&((uint8_t *)msg)[3]==p11_review().status);
    if(scenario>=24)require(((uint8_t *)msg)[7]==1);
    hm++;
    *r=at(10)?INVALID_MODE:NO_ERROR;
}
void STOP_SELF(void){stops++;}

static bool init(void *ctx,unsigned epoch,unsigned profile)
{
    return ctx==&live&&epoch==12&&profile==610;
}
static bool prepare(void *ctx,const L11Sample *x,int32_t f[4])
{
    if(ctx!=&live||x->field[1]!=-100||x->frame!=live||pending)return false;
    if(reenter(24))entry();
    pending=live+1;
    f[0]=(int32_t)pending;
    f[1]=-x->field[1];
    return true;
}
static bool commit(void *ctx,unsigned epoch,unsigned frame)
{
    if(at(9)||ctx!=&live||epoch!=12||frame!=live||pending!=live+1)return false;
    if(reenter(27)){entry();return false;}
    live=pending;
    pending=0;
    if(reenter(25))entry();
    return true;
}
static void discard(void *ctx){require(ctx==&live);pending=0;}
static unsigned points;
static bool clock_guard(P11Stamp *stamp)
{
    unsigned point=points++%5;
    const int32_t delta[]={100000,200000,1200000,1500000,1550000};
    *stamp=P11Stamp{.epoch=12,.frame=k,.point=point,.source=2,.ns=due()+delta[point]};
    if(at(21)&&point==P11_BEFORE)stamp->ns+=2100000;
    if(at(22)&&point==P11_AFTER)stamp->ns+=2100000;
    if(at(23)&&point==P11_RECEIVE)stamp->source=1;
    return true;
}
void exercise(void)
{
    bool warm=scenario==1||scenario==2;
    P11Plan p={.epoch=12,.previous_epoch=warm?11u:0u,.profile=610,.frames=4,
               .release_ns=origin,.warm_restart=warm};
    P11Application a={&live,init,prepare,commit,discard};
    if(scenario==25||scenario==30)p.frames=2;
    bool checked=(scenario>=20&&scenario<24)||scenario>=29;
    bool installed=checked?p11_install_checked(&p,&a,clock_guard):p11_install(&p,&a);
    if(installed&&entry)entry();
    P11Review r=p11_review();
    uint32_t result[]={P11_FAMILY_ID,scenario,r.status,r.cause,r.prepared,r.committed,r.discarded,
                       r.diagnostics,r.hm_failures,hm,stops,live,pending,error};
    require(sent==r.diagnostics&&live==r.committed);
    if(scenario>=24){
        const unsigned reads[]={6,8,8,8,7};
        unsigned test=(scenario-24u)%5u;
        require(r.frame==1&&phase==reads[test]);
        require(r.failed_after_commit==(unsigned)(test==1||test==2));
    }else require(r.failed_after_commit==(unsigned)(scenario==12||scenario==22));
    if(scenario==20)require(r.checked==20);
    for(unsigned j=0;j<14;j++)summary[j]=result[j];
    summary[13]=error;
}
} // extern "C"
