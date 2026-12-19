/* SPDX-License-Identifier: GPL-3.0-or-later
 * Independent host harness for the existing checked APEX owner. The clock
 * samples below describe the enclosing simulated partition. The virtual
 * I/O timeline INSIDE b12_step is a different timeline, not elapsed CPU time. */
#include "launch11.h"
#include "binding11.h"
#include "trajectory11.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#if !defined(P11_HOST) || !defined(P11_FIXTURE) || defined(P11_EXTERNAL) || defined(NDEBUG)
#error A12_ASSERTING_HOST_BUILD_ONLY
#endif

enum Inject { NONE, PRE, POST, FLIP, DATA, OLD, DIAGNOSTIC, NO_TAP, LATE, WAIT, COUNT };
static const char *const errors[COUNT]={"none","pre","post","flip","payload","epoch","output","no-tap","budget","wait"};
static unsigned inject,slot,point,timing,stop_count,hm,sent,observed;
static bool trace,warm;
static void (*task)(void);
static P11Images images;
static E11Bank journal;
static unsigned counter;
#define app (images.bench)
static P11Plan plan;
static uint8_t before[sizeof(B12Run)];
static const int64_t offsets[]={100000,180000,2050000,3220000,3380000};

static bool at(unsigned f){return slot==3u&&inject==f;}
static int64_t due(void){return plan.release_ns+(int64_t)slot*L11_PERIOD_NS;}
static const B12Run *live(void)
{
    const B12Run *state=a12_live(&app);
    assert(state);
    return state;
}

void GET_PARTITION_STATUS(PARTITION_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    p->PERIOD=L11_PERIOD_NS/P11_TICK_NS;
    p->DURATION=4000000/P11_TICK_NS;
    p->OPERATING_MODE=warm?WARM_START:COLD_START;
    *rc=NO_ERROR;
}
void CREATE_SAMPLING_PORT(NAME_TYPE name,MESSAGE_SIZE_TYPE size,PORT_DIRECTION_TYPE dir,
                          SYSTEM_TIME_TYPE refresh,SAMPLING_PORT_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(size==L11_SIZE&&refresh==L11_MAX_AGE_NS/P11_TICK_NS);
    assert(!strcmp(name,dir==DESTINATION?"T11_SIL_IN":"T11_SIL_REVIEW"));
    *id=(SAMPLING_PORT_ID_TYPE)(dir==DESTINATION?4:5);
    *rc=NO_ERROR;
}
void GET_SAMPLING_PORT_STATUS(SAMPLING_PORT_ID_TYPE id,SAMPLING_PORT_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    assert(id==4||id==5);
    p->PORT_DIRECTION=id==4?DESTINATION:SOURCE;
    p->MAX_MESSAGE_SIZE=L11_SIZE;
    p->REFRESH_PERIOD=L11_MAX_AGE_NS/P11_TICK_NS;
    *rc=NO_ERROR;
}
void CREATE_PROCESS(PROCESS_ATTRIBUTE_TYPE *a,PROCESS_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(!task&&a->ENTRY_POINT&&a->BASE_PRIORITY==P11_PRIORITY&&a->STACK_SIZE==P11_STACK_UNITS);
    assert(a->PERIOD==L11_PERIOD_NS/P11_TICK_NS&&a->TIME_CAPACITY==L11_FINISH_NS/P11_TICK_NS);
    assert(!strcmp(a->NAME,"T11_SIL")&&a->DEADLINE==HARD);
    *id=17;
    task=a->ENTRY_POINT;
    *rc=NO_ERROR;
}
void START(PROCESS_ID_TYPE id,RETURN_CODE_TYPE *rc)
{
    assert(id==17&&task);
    *rc=NO_ERROR;
}
void SET_PARTITION_MODE(OPERATING_MODE_TYPE mode,RETURN_CODE_TYPE *rc)
{
    assert(mode==NORMAL);
    *rc=NO_ERROR;
}

void GET_TIME(SYSTEM_TIME_TYPE *ticks,RETURN_CODE_TYPE *rc)
{
    assert(timing<4);
    if(!timing){
        assert(live()->fabric.commits==slot&&!app.pending);
        memcpy(before,live(),sizeof before);
    }
    int64_t offset=offsets[timing];
    if(timing==P11_COMPUTED&&at(LATE))offset=L11_PREPARE_NS;
    *ticks=(due()+offset)/P11_TICK_NS;
    *rc=NO_ERROR;
    timing++;
}

static bool tap(P11Stamp *stamp)
{
    assert(point<=P11_AFTER);
    *stamp=P11Stamp{plan.epoch,slot,point,2,due()+offsets[point]};
    if(point==P11_COMPUTED&&at(NO_TAP))return false;
    if(point==P11_BEFORE){
        assert(app.pending&&!memcmp(before,live(),sizeof before));
        if(at(PRE))stamp->ns+=400000;
        if(at(FLIP))app.bank[1u-app.active].fabric.last[8].delivered.tilt[2]+=.001;
    }
    if(point==P11_AFTER){
        assert(!app.pending&&live()->fabric.commits==slot+1u);
        if(trace&&!trajectory11_write(&live()->flight))return false;
        observed++;
        if(at(POST))stamp->ns+=400000;
    }
    point++;
    return true;
}

void READ_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE dst,MESSAGE_SIZE_TYPE *n,
                           VALIDITY_TYPE *v,RETURN_CODE_TYPE *rc)
{
    assert(id==4&&timing==1&&!app.pending);
    L11Sample data={.type=L11_INPUT,.epoch=plan.epoch,.frame=slot,.profile=plan.profile,
                    .timestamp_ns=(uint64_t)due()};
    if(at(OLD))data.epoch=warm?plan.epoch-1u:plan.epoch+1u;
    if(at(DATA))data.field[0]=1;
    assert(l11_encode(&data,static_cast<uint8_t *>(dst)));
    *n=L11_SIZE;
    *v=VALID;
    *rc=NO_ERROR;
}
void WRITE_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE src,MESSAGE_SIZE_TYPE n,
                            RETURN_CODE_TYPE *rc)
{
    assert(id==5&&timing==3&&n==L11_SIZE&&app.pending);
    assert(!memcmp(before,live(),sizeof before));
    const B12Run *pending=app.bank+(1u-app.active);
    L11Sample data;
    assert(l11_decode(static_cast<const uint8_t *>(src),L11_SIZE,L11_PREPARED,plan.epoch,slot,plan.profile,
                      (uint64_t)(due()+offsets[2]),&data)==L11_OK);
    assert((unsigned)data.field[0]==pending->flight.last.votes&&data.field[1]==1023);
    assert((unsigned)data.field[2]==pending->report.stale_grant);
    assert((unsigned)data.field[3]==pending->report.rejected_mask);
    *rc=at(DIAGNOSTIC)?TIMED_OUT:NO_ERROR;
    if(*rc==NO_ERROR)sent++;
}
void PERIODIC_WAIT(RETURN_CODE_TYPE *rc)
{
    assert(point==5&&timing==4&&!app.pending&&live()->fabric.commits==slot+1u);
    *rc=at(WAIT)?TIMED_OUT:NO_ERROR;
    if(*rc==NO_ERROR){point=timing=0;slot++;}
}
void RAISE_APPLICATION_ERROR(ERROR_CODE_TYPE code,MESSAGE_ADDR_TYPE buf,MESSAGE_SIZE_TYPE n,
                             RETURN_CODE_TYPE *rc)
{
    const auto *message=static_cast<const uint8_t *>(buf);
    assert(code==P11_HM_CODE&&n==8&&message[3]==p11_review().status);
    assert(!hm&&!app.pending);
    ++hm;
    *rc=NO_ERROR;
}
void STOP_SELF(void)
{
    assert(!stop_count);
    ++stop_count;
}

static bool parse(int argc,char **argv)
{
    if(argc<2)return false;
    unsigned i=0;
    while(i<s12_count()&&strcmp(argv[1],s12_name(i)))++i;
    if(i==s12_count())return false;
    plan=P11Plan{.profile=A12_FIRST_PROFILE+i,.frames=M11_FRAMES,
                   .release_ns=INT64_C(1000500000)};
    bool seen=false,limited=false;
    for(int j=2;j<argc;j++){
        if(!strcmp(argv[j],"--warm")&&!warm){warm=true;continue;}
        if(!strcmp(argv[j],"--states")&&!trace){trace=true;continue;}
        if(!strcmp(argv[j],"--inject")&&!seen&&j+1<argc){
            seen=true;
            j++;
            while(inject<COUNT&&strcmp(argv[j],errors[inject]))++inject;
            if(inject==COUNT)return false;
        }else if(!strcmp(argv[j],"--frames")&&!limited&&j+1<argc){
            limited=true;
            const char *s=argv[++j];
            if(!*s||*s=='0')return false;
            plan.frames=0;
            for(;*s;s++){
                if(*s<'0'||*s>'9')return false;
                plan.frames=plan.frames*10u+(unsigned)(*s-'0');
                if(plan.frames>M11_FRAMES)return false;
            }
        }else return false;
    }
    S12Case c;
    if(!s12_lookup(argv[1],&c)||c.onset>=plan.frames)return false;
    return !inject||(plan.frames>=5&&!strcmp(argv[1],"nominal"));
}

/* A real project must provide a durable monotonic store and a distinct
 * witness clock. The host uses two slots in RAM and creates its history
 * explicitly. A warm start discards old flight state, never replays it. */
static bool advance(void *context,unsigned expected,unsigned next,unsigned *seen)
{
    if(context!=&counter||counter!=expected||next!=expected+1u||!seen)return false;
    counter=next;
    *seen=counter;
    return true;
}
static bool boot(void)
{
    const unsigned owner=12u;
    if(warm){
        P11Plan prior={.profile=plan.profile};
        if(e11_reserve(&prior,&journal,owner,0,E11_BYTES,advance,&counter)!=E11_OK)return false;
    }
    plan.epoch=counter+1u;
    P11Launch launch={.major_origin_ns=INT64_C(1000000000),
        .scheduled_release_ns=plan.release_ns,.slot=0,.owner=owner,.profile=plan.profile,
        .frames=plan.frames,.counter=counter,.warm=warm,.bank=&journal,
        .advance=advance,.store=&counter,.witness=tap};
    if(p11_launch(&launch,&images)!=P11_BOOT_STARTED||!task)return false;
    P11BootReview booted=p11_boot_review();
    return booted.epoch==plan.epoch&&booted.due_ns==plan.release_ns&&counter==plan.epoch&&
        booted.reserve==E11_OK&&p11_launch(&launch,&images)==P11_BOOT_REPEAT;
}

int main(int argc,char **argv)
{
    if(!parse(argc,argv)){
        fputs("bench_<family> CASE [--frames N] [--warm] [--states] [--inject FAULT]\n"
              "Use nominal for pre post flip payload epoch output no-tap budget wait.\n",stderr);
        return 2;
    }
    if(trace&&!trajectory11_open())return 4;
    if(!boot())return 5;
    task();
    P11Review r=p11_review();
    assert(stop_count==1&&live()->fabric.commits==r.committed&&r.committed==observed);
    assert(!app.pending&&r.diagnostics==sent&&r.discarded<=1&&hm==(r.status==P11_DONE?0u:1u));
    if(r.committed==slot)assert(!memcmp(before,live(),sizeof before));
    if(!trace){
        printf("family,case,inject,frames,apex,cause,committed,discarded,prepared,diagnostics,"
               "clock_checks,after,hm,last_stage,last_flight,epoch,active_bytes,app_bytes\n");
        printf("%u,%s,%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%s,%s,%u,%zu,%zu\n",
               (unsigned)P11_FAMILY_ID,argv[1],errors[inject],plan.frames,r.status,r.cause,
               r.committed,r.discarded,r.prepared,r.diagnostics,r.checked,r.failed_after_commit,hm,
               b12_reason(app.attempt.cause),m11_code(app.attempt.control),live()->fabric.epoch,
               sizeof(B12Run),sizeof(A12App));
    }
    if(fflush(stdout)||ferror(stdout))return 4;
    return r.status==P11_DONE?0:3;
}
