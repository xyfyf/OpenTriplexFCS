/* SPDX-License-Identifier: GPL-3.0-or-later
 * One-owner ARINC 653 periodic process for a partitioned simulation. The
 * only outgoing messages are PREPARED diagnostics. No aircraft commands. */
#include "apex11.h"
#include "binding11.h"
#include <limits.h>

static P11Review review;
static P11Plan plan;
static P11Application app;
static SAMPLING_PORT_ID_TYPE input_id,output_id;
static bool claimed,running,staged;
static int64_t last_ns,previous_stamp;
static P11Tap monitor;
enum { PERIOD=L11_PERIOD_NS/P11_TICK_NS, CAPACITY=L11_FINISH_NS/P11_TICK_NS,
       REFRESH=L11_MAX_AGE_NS/P11_TICK_NS };
P11Review p11_review(void){return review;}

/* A synchronous reentry can happen inside an application callback. Latch
 * the first fault here. Only the owner may settle the transaction, once
 * the callback has returned and the outcome of commit is known. */
static bool fail(unsigned status,unsigned cause)
{
    if(review.status!=P11_READY&&review.status!=P11_IDLE)return false;
    review.status=status;
    review.cause=cause;
    return false;
}
static void report_failure(void)
{
    if(staged){
        app.discard(app.context);
        review.discarded++;
        staged=false;
    }
    /* A project HM table must define the response to this application code.
     * Report failure once, preserve the original cause, never retry a frame. */
    uint8_t message[8]={'T','1','1',(uint8_t)review.status,(uint8_t)review.cause,
        (uint8_t)(review.frame>>16),(uint8_t)(review.frame>>8),(uint8_t)review.frame};
    RETURN_CODE_TYPE rc=INVALID_MODE;
    RAISE_APPLICATION_ERROR(P11_HM_CODE,message,8,&rc);
    if(rc!=NO_ERROR)review.hm_failures++;
}
static bool clock_ns(int64_t *now)
{
    SYSTEM_TIME_TYPE ticks=-1;
    RETURN_CODE_TYPE rc=INVALID_MODE;
    GET_TIME(&ticks,&rc);
    if(review.status!=P11_READY)return false;
    if(rc!=NO_ERROR||ticks<0||ticks>INT64_MAX/P11_TICK_NS){
        (void)fail(P11_CLOCK,1);
        return false;
    }
    *now=(int64_t)ticks*P11_TICK_NS;
    if(*now<last_ns)return fail(P11_CLOCK,2);
    last_ns=*now;
    return true;
}
/* This is a simulation monitor, not evidence of independent clock hardware.
 * The final check reports an already committed frame. It cannot retract it. */
static bool inspect(unsigned point,int64_t due,int64_t local,uint64_t sample_ns)
{
    if(!monitor)return true;
    review.point=point;
    if(point==P11_AFTER)review.failed_after_commit=1;
    P11Stamp stamp={.frame=UINT_MAX,.point=UINT_MAX,.ns=-1};
    if(!monitor(&stamp)||stamp.ns<0)return fail(P11_WATCH,P11_NO_STAMP);
    if(review.status!=P11_READY)return false;
    if(stamp.epoch!=plan.epoch||stamp.frame!=review.frame||stamp.point!=point||stamp.source!=2)
        return fail(P11_WATCH,P11_STAMP_ID);
    if(review.checked&&stamp.ns<=previous_stamp)return fail(P11_WATCH,P11_STAMP_ORDER);
    previous_stamp=stamp.ns;
    review.checked++;
    if(point!=P11_AFTER){
        int64_t difference=stamp.ns-local;
        if(difference>P11_MAX_DIFFERENCE_NS||difference< -P11_MAX_DIFFERENCE_NS)
            return fail(P11_WATCH,P11_CLOCK_SKEW);
    }
    constexpr int64_t uncertainty=P11_UNCERTAINTY_NS;
    const int64_t offset=stamp.ns-due;
    if(point==P11_AFTER){
        if(offset<0||offset>=L11_FINISH_NS-uncertainty)
            return fail(P11_WATCH,P11_OVERRUN_AFTER);
        review.failed_after_commit=0;
        return true;
    }
    if(offset<P11_UNCERTAINTY_NS||
       (point==P11_RELEASE&&offset>L11_START_NS-uncertainty)||
       ((point==P11_RECEIVE||point==P11_COMPUTED)&&offset>=L11_PREPARE_NS-uncertainty)||
       (point==P11_BEFORE&&offset>=L11_FINISH_NS-uncertainty-P11_TAIL_NS))
        return fail(P11_WATCH,P11_WINDOW);
    if(point==P11_RECEIVE){
        uint64_t now=(uint64_t)stamp.ns;
        if(sample_ns>now||now-sample_ns<2u*P11_UNCERTAINTY_NS||
           now-sample_ns>L11_MAX_AGE_NS-2u*P11_UNCERTAINTY_NS)
            return fail(P11_WATCH,P11_STAMP_AGE);
    }
    return true;
}
static bool open_port(NAME_TYPE name,PORT_DIRECTION_TYPE dir,SAMPLING_PORT_ID_TYPE *id)
{
    RETURN_CODE_TYPE rc=INVALID_MODE;
    SAMPLING_PORT_STATUS_TYPE attributes={};
    *id=P11_UNSET_PORT_ID;
    CREATE_SAMPLING_PORT(name,L11_SIZE,dir,REFRESH,id,&rc);
    if(rc!=NO_ERROR||*id==P11_UNSET_PORT_ID)return false;
    rc=INVALID_MODE;
    attributes.PORT_DIRECTION=dir==DESTINATION?SOURCE:DESTINATION;
    GET_SAMPLING_PORT_STATUS(*id,&attributes,&rc);
    return rc==NO_ERROR&&attributes.MAX_MESSAGE_SIZE==L11_SIZE&&
           attributes.REFRESH_PERIOD==REFRESH&&attributes.PORT_DIRECTION==dir;
}
static bool cycle(unsigned k)
{
    const int64_t due=plan.release_ns+(int64_t)k*L11_PERIOD_NS;
    int64_t start=-1,received=-1,computed=-1,finish=-1;
    if(!clock_ns(&start))return false;
    if(start<due)return fail(P11_EARLY,0);
    if(start-due>L11_START_NS)return fail(P11_LATE,0);
    if(!inspect(P11_RELEASE,due,start,0))return false;
    if(start-due>review.peak_start_ns)review.peak_start_ns=start-due;
    RETURN_CODE_TYPE rc=INVALID_MODE;
    MESSAGE_SIZE_TYPE length=0;
    VALIDITY_TYPE valid=INVALID;
    uint8_t message[L11_SIZE]={};
    READ_SAMPLING_MESSAGE(input_id,message,&length,&valid,&rc);
    if(review.status!=P11_READY)return false;
    if(rc!=NO_ERROR||valid!=VALID)return fail(P11_INPUT,0);
    if(length!=L11_SIZE)return fail(P11_INPUT,L11_LENGTH);
    if(!clock_ns(&received))return false;
    if(received-due>=L11_PREPARE_NS)return fail(P11_BUDGET,1);
    L11Sample sample;
    unsigned reason=l11_decode(message,L11_SIZE,L11_INPUT,plan.epoch,k,plan.profile,
                               (uint64_t)received,&sample);
    if(reason)return fail(P11_INPUT,reason);
    if(!inspect(P11_RECEIVE,due,received,sample.timestamp_ns))return false;
    L11Sample diagnostic={.type=L11_PREPARED,.epoch=plan.epoch,.frame=k,.profile=plan.profile};
    staged=true;
    bool ok=app.prepare(app.context,&sample,diagnostic.field);
    if(review.status!=P11_READY)return false;
    if(!ok)return fail(P11_APP,1);
    review.prepared++;
    if(!clock_ns(&computed))return false;
    if(computed-due>review.peak_prepare_ns)review.peak_prepare_ns=computed-due;
    if(computed-due>=L11_PREPARE_NS)return fail(P11_BUDGET,2);
    if(!inspect(P11_COMPUTED,due,computed,0))return false;
    diagnostic.timestamp_ns=(uint64_t)computed;
    if(!l11_encode(&diagnostic,message))return fail(P11_APP,2);
    rc=INVALID_MODE;
    WRITE_SAMPLING_MESSAGE(output_id,message,L11_SIZE,&rc);
    if(rc!=NO_ERROR)return fail(P11_OUTPUT,0);
    review.diagnostics++;
    if(review.status!=P11_READY)return false;
    if(!clock_ns(&finish))return false;
    if(finish-due>review.peak_finish_ns)review.peak_finish_ns=finish-due;
    if(finish-due>=L11_FINISH_NS)return fail(P11_BUDGET,3);
    if(!inspect(P11_BEFORE,due,finish,0))return false;
    /* The optional guard reserves an assumed tail. Preemption beyond the
     * reserve can be detected only after the local state has changed. */
    if(!app.commit(app.context,plan.epoch,k))return fail(P11_COMMIT,0);
    staged=false;
    review.committed++;
    if(review.status!=P11_READY){
        review.failed_after_commit=1;
        return false;
    }
    return inspect(P11_AFTER,due,0,0);
}
static void periodic_process(void)
{
    if(running){(void)fail(P11_REENTRY,0);return;}
    if(review.status!=P11_READY)return;
    running=true;
    for(unsigned k=0;k<plan.frames;k++){
        review.frame=k;
        if(!cycle(k))break;
        if(k+1u==plan.frames){review.status=P11_DONE;break;}
        RETURN_CODE_TYPE rc=INVALID_MODE;
        PERIODIC_WAIT(&rc);
        if(rc!=NO_ERROR)(void)fail(P11_WAIT,0);
        if(review.status!=P11_READY){
            review.failed_after_commit=1;
            break;
        }
    }
    if(review.status!=P11_DONE)report_failure();
    running=false;
    STOP_SELF();
}
static bool install(const P11Plan *p,const P11Application *a,P11Tap tap,bool checked)
{
    if(claimed||review.status!=P11_IDLE)return false;
    claimed=true;
    if((checked&&!tap)||!p||!a||!a->initialize||!a->prepare||!a->discard||!a->commit||!a->context||
       !p->frames||p->frames>40000u||!p->epoch||p->epoch<=p->previous_epoch||
       p->warm_restart!=(p->previous_epoch!=0u)||!p->profile||p->release_ns<0||
       p->release_ns%P11_TICK_NS||p->release_ns>INT64_MAX-(int64_t)p->frames*L11_PERIOD_NS)
        return fail(P11_ARGUMENT,0);
    monitor=tap;
    plan=*p;
    app=*a;
    review.epoch=p->epoch;
    PARTITION_STATUS_TYPE part={};
    part.OPERATING_MODE=NORMAL;
    RETURN_CODE_TYPE rc=INVALID_MODE;
    GET_PARTITION_STATUS(&part,&rc);
    if(rc!=NO_ERROR||part.PERIOD!=PERIOD||part.DURATION<CAPACITY||part.DURATION>PERIOD||
       part.OPERATING_MODE!=(p->warm_restart?WARM_START:COLD_START))
        return fail(P11_CONFIGURATION,0);
    NAME_TYPE input="T11_SIL_IN",output="T11_SIL_REVIEW";
    if(!open_port(input,DESTINATION,&input_id))return fail(P11_PORT,1);
    if(!open_port(output,SOURCE,&output_id)||input_id==output_id)return fail(P11_PORT,2);
    if(!app.initialize(app.context,p->epoch,p->profile))return fail(P11_APP,0);
    PROCESS_ATTRIBUTE_TYPE attributes={};
    const char name[]="T11_SIL";
    static_assert(sizeof attributes.NAME>=sizeof name,"APEX process name");
    for(unsigned i=0;i<sizeof name;i++)attributes.NAME[i]=name[i];
    attributes.PERIOD=PERIOD;
    attributes.TIME_CAPACITY=CAPACITY;
    attributes.BASE_PRIORITY=P11_PRIORITY;
    attributes.STACK_SIZE=P11_STACK_UNITS;
    attributes.DEADLINE=HARD;
    attributes.ENTRY_POINT=periodic_process;
    PROCESS_ID_TYPE id=P11_UNSET_PROCESS_ID;
    rc=INVALID_MODE;
    CREATE_PROCESS(&attributes,&id,&rc);
    if(rc!=NO_ERROR||id==P11_UNSET_PROCESS_ID)return fail(P11_PROCESS,0);
    rc=INVALID_MODE;
    START(id,&rc);
    if(rc!=NO_ERROR)return fail(P11_START,0);
    review.status=P11_READY;
    rc=INVALID_MODE;
    SET_PARTITION_MODE(NORMAL,&rc);
    if(rc!=NO_ERROR)return fail(P11_MODE,0);
    return true;
}
bool p11_install(const P11Plan *p,const P11Application *a)
{
    return install(p,a,0,false);
}
bool p11_install_checked(const P11Plan *p,const P11Application *a,P11Tap tap)
{
    return install(p,a,tap,true);
}
