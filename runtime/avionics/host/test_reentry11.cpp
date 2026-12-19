/* SPDX-License-Identifier: GPL-3.0-or-later
 * One partition, one owner, one synchronous interruption experiment per
 * process. The application and its double buffer are the real host models.
 * Only the service calls and recursive invocation are scripted here. */
#include "apex11.h"
#include "binding11.h"
#include "mission_port11.h"
#include "sil11.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#if defined(NDEBUG) || !defined(P11_HOST)
#error Host assertions required
#endif

static const char *event;
static void (*entry)(void);
static P11Plan plan;
static P11Application app;
static S11Trial hover;
static P11Mission tilt;
static T10Run saved_hover;
static M11Run saved_tilt;
static bool mission,nested;
static unsigned k,target,hits,clocks,taps,writes,reports,discards,stops;
static unsigned hm_status,hm_cause,hm_frame;

static bool at(const char *site){return k==target&&!strcmp(event,site);}
static bool staged(void){return mission?tilt.staged:s11_pending(&hover)!=NULL;}
static unsigned live(void)
{
    return mission?p11_live(&tilt)->next:s11_current(&hover)->sink.committed;
}
static int64_t due(void){return plan.release_ns+(int64_t)k*L11_PERIOD_NS;}

static bool interrupt(const char *site)
{
    if(!at(site))return false;
    assert(entry&&!nested);
    nested=true;
    ++hits;
    entry();
    nested=false;
    return true;
}

void GET_PARTITION_STATUS(PARTITION_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    p->PERIOD=L11_PERIOD_NS/P11_TICK_NS;
    p->DURATION=4000000/P11_TICK_NS;
    p->OPERATING_MODE=plan.warm_restart?WARM_START:COLD_START;
    *rc=NO_ERROR;
}
void CREATE_SAMPLING_PORT(NAME_TYPE name,MESSAGE_SIZE_TYPE size,PORT_DIRECTION_TYPE dir,
                          SYSTEM_TIME_TYPE refresh,SAMPLING_PORT_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(name[0]=='T'&&size==L11_SIZE&&refresh==L11_MAX_AGE_NS/P11_TICK_NS);
    *id=(SAMPLING_PORT_ID_TYPE)(dir==SOURCE?2:1);
    *rc=NO_ERROR;
}
void GET_SAMPLING_PORT_STATUS(SAMPLING_PORT_ID_TYPE id,SAMPLING_PORT_STATUS_TYPE *p,
                              RETURN_CODE_TYPE *rc)
{
    p->MAX_MESSAGE_SIZE=L11_SIZE;
    p->REFRESH_PERIOD=L11_MAX_AGE_NS/P11_TICK_NS;
    p->PORT_DIRECTION=id==1?DESTINATION:SOURCE;
    *rc=NO_ERROR;
}
void CREATE_PROCESS(PROCESS_ATTRIBUTE_TYPE *a,PROCESS_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(!entry&&a->ENTRY_POINT);
    entry=a->ENTRY_POINT;
    *id=12;
    *rc=NO_ERROR;
}
void START(PROCESS_ID_TYPE id,RETURN_CODE_TYPE *rc){assert(id==12);*rc=NO_ERROR;}
void SET_PARTITION_MODE(OPERATING_MODE_TYPE mode,RETURN_CODE_TYPE *rc)
{
    assert(mode==NORMAL);
    *rc=NO_ERROR;
}
void GET_TIME(SYSTEM_TIME_TYPE *now,RETURN_CODE_TYPE *rc)
{
    static const int offsets[]={100000,180000,1210000,1400000};
    static const char *const site[]={"start","received","computed","finish"};
    unsigned phase=clocks++%4u;
    assert(!nested&&(clocks-1u)/4u==k);
    if(!phase){
        assert(live()==k&&!staged());
        if(mission)memcpy(&saved_tilt,p11_live(&tilt),sizeof saved_tilt);
        else memcpy(&saved_hover,s11_current(&hover),sizeof saved_hover);
    }
    *now=(due()+offsets[phase])/P11_TICK_NS;
    *rc=NO_ERROR;
    interrupt(site[phase]);
}
void READ_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE dst,MESSAGE_SIZE_TYPE *n,
                           VALIDITY_TYPE *valid,RETURN_CODE_TYPE *rc)
{
    assert(id==1&&!nested&&live()==k);
    L11Sample s={.type=L11_INPUT,.epoch=plan.epoch,.frame=k,.profile=plan.profile,
                 .timestamp_ns=(uint64_t)due()};
    assert(l11_encode(&s,static_cast<uint8_t *>(dst)));
    *n=L11_SIZE;
    *valid=VALID;
    *rc=NO_ERROR;
    interrupt("read");
}
void WRITE_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE src,MESSAGE_SIZE_TYPE n,
                            RETURN_CODE_TYPE *rc)
{
    assert(id==2&&src&&n==L11_SIZE&&staged()&&live()==k&&!nested);
    interrupt("write");
    if(interrupt("write-fail")){*rc=TIMED_OUT;return;}
    writes++;
    *rc=NO_ERROR;
}
void PERIODIC_WAIT(RETURN_CODE_TYPE *rc)
{
    assert(!nested&&live()==k+1&&!staged());
    interrupt("wait");
    *rc=interrupt("wait-fail")||at("timeout")?TIMED_OUT:NO_ERROR;
    ++k;
}
void RAISE_APPLICATION_ERROR(ERROR_CODE_TYPE code,MESSAGE_ADDR_TYPE buf,MESSAGE_SIZE_TYPE n,
                             RETURN_CODE_TYPE *rc)
{
    const uint8_t *m=static_cast<const uint8_t *>(buf);
    assert(!nested&&!reports&&!staged()&&code==P11_HM_CODE&&n==8&&!memcmp(m,"T11",3));
    reports++;
    hm_status=m[3];
    hm_cause=m[4];
    hm_frame=((unsigned)m[5]<<16)|((unsigned)m[6]<<8)|(unsigned)m[7];
    interrupt("report");
    interrupt("repeat");
    *rc=interrupt("report-fail")?INVALID_MODE:NO_ERROR;
}
void STOP_SELF(void){assert(!nested&&!stops);stops++;}

static bool monitor(P11Stamp *out)
{
    static const int offsets[]={100000,180000,1210000,1400000,1430000};
    static const char *const site[]={"tap-start","tap-read","tap-computed","tap-before","tap-after"};
    unsigned point=taps++%5u;
    assert(!nested&&(taps-1u)/5u==k);
    *out=P11Stamp{.epoch=plan.epoch,.frame=k,.point=point,.source=2,.ns=due()+offsets[point]};
    interrupt(site[point]);
    return true;
}
static bool initialize(void *ctx,unsigned epoch,unsigned profile)
{
    if(at("install")){
        ++hits;
        assert(!p11_install(&plan,&app));
        assert(!p11_install_checked(&plan,&app,NULL));
        assert(!p11_install_checked(&plan,&app,monitor));
    }
    return app.initialize(ctx,epoch,profile);
}
static bool prepare(void *ctx,const L11Sample *s,int32_t d[4])
{
    assert(!nested&&!staged()&&s->frame==live());
    interrupt("prepare-before");
    assert(app.prepare(ctx,s,d)&&staged());
    interrupt("prepare-after");
    interrupt("repeat");
    return !interrupt("prepare-fail");
}
static bool commit(void *ctx,unsigned epoch,unsigned frame)
{
    assert(!nested&&staged()&&live()==frame);
    if(at("discard")||at("report")||at("report-fail")||interrupt("commit-fail"))return false;
    interrupt("commit-before");
    assert(app.commit(ctx,epoch,frame)&&!staged()&&live()==frame+1);
    interrupt("commit-after");
    return true;
}
static void discard(void *ctx)
{
    assert(!nested&&!discards&&staged());
    discards++;
    interrupt("discard");
    interrupt("repeat");
    app.discard(ctx);
}

int main(int argc,char **argv)
{
    if(argc!=6)return 2;
    mission=!strcmp(argv[1],"tilt");
    bool warm=!strcmp(argv[2],"warm"),checked=!strcmp(argv[3],"checked");
    if((!mission&&strcmp(argv[1],"hover"))||(!warm&&strcmp(argv[2],"cold"))||
       (!checked&&strcmp(argv[3],"single"))||strlen(argv[4])!=1||
       argv[4][0]<'0'||argv[4][0]>'2')return 2;
    target=(unsigned)(argv[4][0]-'0');
    event=argv[5];
    plan=P11Plan{.epoch=12,.previous_epoch=warm?11u:0u,
                   .profile=mission?static_cast<unsigned>(P11_PROFILE_NOMINAL):610u,.frames=3,
                   .release_ns=INT64_C(1000000000),.warm_restart=warm};
    app=mission?p11_mission(&tilt):p11_sil(&hover);
    P11Application wrapped={app.context,initialize,prepare,commit,discard};
    assert(checked?p11_install_checked(&plan,&wrapped,monitor):p11_install(&plan,&wrapped));
    assert(entry);
    entry();
    P11Review r=p11_review();
    if(!hits&&strcmp(event,"normal")&&strcmp(event,"timeout"))return 2;
    assert(stops==1&&!staged()&&live()==r.committed&&discards==r.discarded&&writes==r.diagnostics);
    if(reports){
        assert(hm_status==r.status&&hm_cause==r.cause&&hm_frame==r.frame);
        if(!r.failed_after_commit){
            if(mission)assert(!memcmp(&saved_tilt,p11_live(&tilt),sizeof saved_tilt));
            else assert(!memcmp(&saved_hover,s11_current(&hover),sizeof saved_hover));
        }
    }
    /* A late invocation must not run another frame or report twice. */
    entry();
    P11Review again=p11_review();
    assert(again.status==r.status&&again.cause==r.cause&&again.frame==r.frame&&
           again.committed==r.committed&&live()==r.committed&&stops==1);
    printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
           (unsigned)P11_FAMILY_ID,hits,r.status,r.cause,r.frame,r.prepared,writes,live(),
           discards,r.failed_after_commit,reports,r.hm_failures,clocks,taps,r.checked);
    return 0;
}
