/* SPDX-License-Identifier: GPL-3.0-or-later
 * One fresh process per synthetic call sequence. The service doubles below
 * deliberately contain no supplier implementation. */
#include "sil11.h"
#include "stats11.h"
#include "trajectory11.h"
#include "mission_port11.h"
#include "binding11.h"
#include <assert.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#ifdef NDEBUG
#error Assertions required
#endif
#define AT(name) (!strcmp(scenario,name))
#define FAULT(name) (slot==1u&&AT(name))
static const char *scenario;
static const int64_t base=INT64_C(1000000000);
static unsigned slot,clocks,stops,reports,sends,first_loss;
static uint64_t signature=UINT64_C(14695981039346656037),pending_signature;
static void (*entry)(void);
static S11Trial images;
static T10Run snapshot;
static P11Mission mission;
static M11Run mission_saved;
static bool mission_case,timing,trace;
static unsigned taps;
static bool pending(void)
{
    return mission_case?mission.staged:s11_pending(&images)!=NULL;
}
static unsigned committed(void)
{
    return mission_case?p11_live(&mission)->next:s11_current(&images)->sink.committed;
}
static P11Application delegate;
static P11Plan config;

void GET_PARTITION_STATUS(PARTITION_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    *rc=AT("part_error")?INVALID_MODE:NO_ERROR;
    p->PERIOD=L11_PERIOD_NS/P11_TICK_NS+(AT("period")?1:0);
    p->DURATION=(AT("short")?3499000:4000000)/P11_TICK_NS;
    p->OPERATING_MODE=AT("wrong_mode")?NORMAL:config.warm_restart?WARM_START:COLD_START;
}
void CREATE_SAMPLING_PORT(NAME_TYPE name,MESSAGE_SIZE_TYPE size,PORT_DIRECTION_TYPE dir,
                          SYSTEM_TIME_TYPE refresh,SAMPLING_PORT_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(size==L11_SIZE&&refresh==L11_MAX_AGE_NS/P11_TICK_NS);
    assert(!strcmp(name,dir==DESTINATION?"T11_SIL_IN":"T11_SIL_REVIEW"));
    if(AT("empty_port_id")){*rc=NO_ERROR;return;}
    *id=(SAMPLING_PORT_ID_TYPE)(dir==DESTINATION||AT("collision")?8:9);
    *rc=(dir==DESTINATION?AT("no_input"):AT("no_output"))?INVALID_MODE:NO_ERROR;
}
void GET_SAMPLING_PORT_STATUS(SAMPLING_PORT_ID_TYPE id,SAMPLING_PORT_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    if(!AT("empty_query_rc"))*rc=AT("port_query")?INVALID_MODE:NO_ERROR;
    p->REFRESH_PERIOD=L11_MAX_AGE_NS/P11_TICK_NS+(AT("refresh")?1:0);
    p->MAX_MESSAGE_SIZE=AT("port_size")?L11_SIZE+4:L11_SIZE;
    if(!AT("empty_direction")||id==8)
        p->PORT_DIRECTION=id==8&&!AT("direction")?DESTINATION:SOURCE;
}
void CREATE_PROCESS(PROCESS_ATTRIBUTE_TYPE *a,PROCESS_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(!entry&&a->ENTRY_POINT&&!strcmp(a->NAME,"T11_SIL"));
    assert(a->PERIOD==L11_PERIOD_NS/P11_TICK_NS&&a->TIME_CAPACITY==L11_FINISH_NS/P11_TICK_NS);
    assert(a->STACK_SIZE==P11_STACK_UNITS&&a->BASE_PRIORITY==P11_PRIORITY&&a->DEADLINE==HARD);
    entry=a->ENTRY_POINT;
    if(!AT("empty_process_id"))*id=12;
    *rc=AT("create")?INVALID_MODE:NO_ERROR;
}
void START(PROCESS_ID_TYPE id,RETURN_CODE_TYPE *rc)
{
    assert(id==12);
    if(!AT("empty_start_rc"))*rc=AT("start")?INVALID_MODE:NO_ERROR;
}
void SET_PARTITION_MODE(OPERATING_MODE_TYPE m,RETURN_CODE_TYPE *rc)
{
    assert(m==NORMAL);
    if(!AT("empty_mode_rc"))*rc=AT("mode")?INVALID_MODE:NO_ERROR;
}
static int64_t due(void){return base+(int64_t)slot*L11_PERIOD_NS;}
static bool second_clock(P11Stamp *out)
{
    const int64_t offsets[]={100000,180000,1210000,1400000,1430000};
    unsigned point=taps++%5u;
    assert(point<5&&slot==(taps-1u)/5u);
    out->epoch=config.epoch;
    if(!AT("missing_frame"))out->frame=slot;
    if(!AT("missing_point"))out->point=point;
    out->source=2;
    out->ns=due()+offsets[point];
    if(slot==7608u){
        if(AT("tilt_checked_pre")&&point==P11_BEFORE)out->ns+=2200000;
        if(AT("tilt_checked_post")&&point==P11_AFTER)out->ns+=2200000;
    }
    return true;
}
void GET_TIME(SYSTEM_TIME_TYPE *now,RETURN_CODE_TYPE *rc)
{
    static const int64_t offsets[]={100000,180000,1210000,1400000};
    unsigned phase=clocks++%4u;
    assert(clocks<=4u*(slot+1u));
    int64_t offset=offsets[phase];
    if(!phase){
        if(timing)host_begin11();
        assert(committed()==slot);
        if(mission_case)memcpy(&mission_saved,p11_live(&mission),sizeof mission_saved);
        else memcpy(&snapshot,s11_current(&images),sizeof snapshot);
        if(FAULT("early"))offset=-P11_TICK_NS;
        if(FAULT("late"))offset=L11_START_NS+P11_TICK_NS;
        if(FAULT("skip"))offset=L11_PERIOD_NS;
        if(FAULT("last_start"))offset=L11_START_NS;
    }else if(phase==1){
        if(FAULT("last_start"))offset=L11_START_NS;
        if(FAULT("read_slow"))offset=L11_PREPARE_NS;
        if(FAULT("rewind"))offset=50000;
    }else if(phase==2){
        if(FAULT("prepare_slow"))offset=L11_PREPARE_NS;
        if(FAULT("last_prepare"))offset=L11_PREPARE_NS-P11_TICK_NS;
    }else{
        if(FAULT("last_prepare")||FAULT("last_finish"))offset=L11_FINISH_NS-P11_TICK_NS;
        if(FAULT("finish_slow")||FAULT("hm_failed"))offset=L11_FINISH_NS;
        if(FAULT("finish_rewind"))offset=1000000;
        if((AT("tilt_late")&&slot==9800u)||(AT("tilt_air_late")&&slot==7600u)||
           (AT("tilt_supply_late")&&slot==7608u))offset=L11_FINISH_NS;
    }
    static const char *const blank[]={
        "clock_empty_start","clock_empty_read","clock_empty_prepare","clock_empty_finish"
    };
    if(FAULT(blank[phase])){*rc=NO_ERROR;return;}
    *now=(due()+offset)/P11_TICK_NS;
    if(FAULT("empty_time_rc"))return;
    if(FAULT("negative"))*now=-1;
    if(FAULT("overflow_ticks"))*now=INT64_MAX;
    *rc=((FAULT("clock")&&phase==0)||(FAULT("clock_read")&&phase==1)||
         (FAULT("clock_prepare")&&phase==2)||(FAULT("clock_finish")&&phase==3))
         ?INVALID_MODE:NO_ERROR;
}
void READ_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE dst,MESSAGE_SIZE_TYPE *size,
                          VALIDITY_TYPE *v,RETURN_CODE_TYPE *rc)
{
    assert(id==8&&clocks==4u*slot+1u);
    *size=FAULT("truncate")?L11_SIZE-1:L11_SIZE;
    *v=FAULT("invalid")?INVALID:VALID;
    *rc=FAULT("read")?INVALID_MODE:NO_ERROR;
    L11Sample s={.type=L11_INPUT,.epoch=config.epoch,.frame=slot,.profile=config.profile,
                 .timestamp_ns=(uint64_t)due(),.field={300,-200,-400,40}};
    if(mission_case)memset(s.field,0,sizeof s.field);
    if(AT("tilt_payload")&&slot==1u)s.field[0]=1;
    if(FAULT("replay"))s.frame--;
    if(FAULT("old_image"))s.epoch--;
    if(FAULT("wrong_profile"))s.profile++;
    if(FAULT("future"))s.timestamp_ns+=180001u;
    if(FAULT("stale"))s.timestamp_ns-=1820001u;
    if(FAULT("last_age"))s.timestamp_ns-=1820000u;
    if(FAULT("reflected")){
        s.type=L11_PREPARED;
        memset(s.field,0,sizeof s.field);
    }
    assert(l11_encode(&s,static_cast<uint8_t *>(dst)));
    if(FAULT("crc"))((uint8_t *)dst)[23]^=1;
}
void WRITE_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE src,MESSAGE_SIZE_TYPE n,
                            RETURN_CODE_TYPE *rc)
{
    assert(id==9&&n==L11_SIZE&&clocks==4u*slot+3u);
    assert(pending()&&committed()==slot);
    if(mission_case){
        assert(!memcmp(&mission_saved,p11_live(&mission),sizeof mission_saved));
        assert(mission.image[1u-mission.active].next==slot+1u);
    }else{
        assert(!memcmp(&snapshot,s11_current(&images),sizeof snapshot));
        assert(s11_pending(&images)->sink.committed==slot+1);
    }
    L11Sample d;
    uint64_t t=(uint64_t)due()+(FAULT("last_prepare")?L11_PREPARE_NS-P11_TICK_NS:1210000);
    assert(!l11_decode(static_cast<const uint8_t *>(src),L11_SIZE,L11_PREPARED,config.epoch,slot,config.profile,t,&d));
    if(mission_case){
        const M11Record *r=&mission.image[1u-mission.active].last;
        assert((unsigned)d.field[0]==r->votes&&(unsigned)d.field[1]==r->phase);
        assert((unsigned)d.field[2]==r->air_flags&&(unsigned)d.field[3]==r->limited);
    }else assert(d.field[0]==7&&d.field[1]==0&&d.field[2]==0&&d.field[3]==0);
    if(FAULT("empty_write_rc"))return;
    *rc=FAULT("write")?TIMED_OUT:NO_ERROR;
    if(*rc==NO_ERROR){
        sends++;
        pending_signature=signature;
        const uint8_t *bytes=static_cast<const uint8_t *>(src);
        for(unsigned i=0;i<L11_SIZE;i++){
            pending_signature^=bytes[i];
            pending_signature*=UINT64_C(1099511628211);
        }
    }
}
void PERIODIC_WAIT(RETURN_CODE_TYPE *rc)
{
    if(timing)host_end11();
    assert(!pending()&&committed()==slot+1);
    assert(clocks==4u*(slot+1u));
    *rc=FAULT("wait")?TIMED_OUT:NO_ERROR;
    slot++;
}
void RAISE_APPLICATION_ERROR(ERROR_CODE_TYPE code,MESSAGE_ADDR_TYPE buf,MESSAGE_SIZE_TYPE n,
                             RETURN_CODE_TYPE *rc)
{
    const uint8_t *m=static_cast<const uint8_t *>(buf);
    assert(code==P11_HM_CODE&&n==8&&!reports&&m[3]==p11_review().status);
    assert(!pending());
    reports++;
    *rc=AT("hm_failed")?INVALID_MODE:NO_ERROR;
}
void STOP_SELF(void)
{
    if(timing)host_end11();
    assert(!stops);
    stops++;
}

static bool init(void *state,unsigned epoch,unsigned profile)
{
    return !AT("init")&&delegate.initialize(state,epoch,profile);
}
static bool prepare(void *state,const L11Sample *s,int32_t d[4])
{
    bool ok=delegate.prepare(state,s,d);
    if(FAULT("tilt_payload")||(AT("tilt_no_exit")&&slot==1003u)||
       ((AT("tilt_pair")||AT("tilt_height_all"))&&slot==7600u)){
        assert(!ok);return false;
    }
    assert(ok);
    if(FAULT("bad_diag"))d[2]=-1;
    if(FAULT("recursive"))entry();
    return !FAULT("app");
}
static bool commit(void *state,unsigned epoch,unsigned frame)
{
    if(FAULT("no_commit"))return false;
    if(!delegate.commit(state,epoch,frame))return false;
    if(trace)assert(trajectory11_write(p11_live(&mission)));
    signature=pending_signature;
    if(mission_case&&p11_live(&mission)->supply_lost&&!first_loss)first_loss=frame;
    return true;
}

typedef struct {const char *name;unsigned status,cause,committed,discarded;} Expected;
#define INIT(s,r,c) {s,r,c,0,0}
#define PRE(s,r,c) {s,r,c,1,0}
#define POST(s,r,c) {s,r,c,1,1}
#define OK(s) {s,P11_DONE,0,3,0}
static const Expected cases[]={
    {"tilt",P11_DONE,0,M11_FRAMES,0},{"tilt_air",P11_DONE,0,M11_FRAMES,0},
    {"tilt_late",P11_BUDGET,3,9800,1},POST("tilt_payload",P11_APP,1),
    {"tilt_turn",P11_DONE,0,M11_FRAMES,0},{"tilt_retain",P11_DONE,0,M11_FRAMES,0},
    {"tilt_no_exit",P11_APP,1,1003,1},
    {"tilt_height",P11_DONE,0,M11_FRAMES,0},{"tilt_jam",P11_DONE,0,M11_FRAMES,0},
    {"tilt_loss",P11_DONE,0,M11_FRAMES,0},{"tilt_supply",P11_DONE,0,M11_FRAMES,0},
    {"tilt_silent",P11_DONE,0,M11_FRAMES,0},{"tilt_pair",P11_APP,1,7600,1},
    {"tilt_height_all",P11_APP,1,7600,1},{"tilt_air_late",P11_BUDGET,3,7600,1},
    {"tilt_supply_late",P11_BUDGET,3,7608,1},
    {"tilt_checked",P11_DONE,0,M11_FRAMES,0},
    {"tilt_checked_pre",P11_WATCH,P11_CLOCK_SKEW,7608,1},
    {"tilt_checked_post",P11_WATCH,P11_OVERRUN_AFTER,7609,0},
    INIT("missing_frame",P11_WATCH,P11_STAMP_ID),INIT("missing_point",P11_WATCH,P11_STAMP_ID),
    {"cold",P11_DONE,0,400,0},{"warm",P11_DONE,0,400,0},
    OK("last_start"),OK("last_prepare"),OK("last_finish"),OK("last_age"),
    INIT("zero",P11_ARGUMENT,0),INIT("negative_release",P11_ARGUMENT,0),
    INIT("epoch_reuse",P11_ARGUMENT,0),INIT("missing_epoch",P11_ARGUMENT,0),
    INIT("overflow_release",P11_ARGUMENT,0),INIT("too_many",P11_ARGUMENT,0),
    INIT("missing_callback",P11_ARGUMENT,0),INIT("part_error",P11_CONFIGURATION,0),
    INIT("period",P11_CONFIGURATION,0),INIT("short",P11_CONFIGURATION,0),
    INIT("wrong_mode",P11_CONFIGURATION,0),INIT("no_input",P11_PORT,1),
    INIT("no_output",P11_PORT,2),INIT("collision",P11_PORT,2),
    INIT("port_query",P11_PORT,1),INIT("port_size",P11_PORT,1),
    INIT("refresh",P11_PORT,1),INIT("direction",P11_PORT,1),INIT("init",P11_APP,0),
    INIT("empty_port_id",P11_PORT,1),INIT("empty_process_id",P11_PROCESS,0),
    INIT("empty_query_rc",P11_PORT,1),INIT("empty_direction",P11_PORT,2),
    INIT("empty_start_rc",P11_START,0),INIT("empty_mode_rc",P11_MODE,0),
    INIT("create",P11_PROCESS,0),INIT("start",P11_START,0),INIT("mode",P11_MODE,0),
    PRE("early",P11_EARLY,0),PRE("late",P11_LATE,0),PRE("skip",P11_LATE,0),
    PRE("negative",P11_CLOCK,1),PRE("clock",P11_CLOCK,1),PRE("clock_read",P11_CLOCK,1),
    PRE("clock_empty_start",P11_CLOCK,1),PRE("clock_empty_read",P11_CLOCK,1),
    POST("clock_empty_prepare",P11_CLOCK,1),POST("clock_empty_finish",P11_CLOCK,1),
    PRE("empty_time_rc",P11_CLOCK,1),POST("empty_write_rc",P11_OUTPUT,0),
    PRE("rewind",P11_CLOCK,2),PRE("read_slow",P11_BUDGET,1),
    PRE("read",P11_INPUT,0),PRE("invalid",P11_INPUT,0),PRE("truncate",P11_INPUT,L11_LENGTH),
    PRE("crc",P11_INPUT,L11_CRC),PRE("reflected",P11_INPUT,L11_TYPE),
    PRE("wrong_profile",P11_INPUT,L11_TYPE),PRE("old_image",P11_INPUT,L11_EPOCH),
    PRE("replay",P11_INPUT,L11_SEQUENCE),PRE("stale",P11_INPUT,L11_TIME),
    PRE("future",P11_INPUT,L11_TIME),POST("app",P11_APP,1),POST("bad_diag",P11_APP,2),
    POST("recursive",P11_REENTRY,0),POST("clock_prepare",P11_CLOCK,1),
    POST("prepare_slow",P11_BUDGET,2),POST("write",P11_OUTPUT,0),
    POST("clock_finish",P11_CLOCK,1),POST("finish_rewind",P11_CLOCK,2),
    POST("finish_slow",P11_BUDGET,3),POST("hm_failed",P11_BUDGET,3),
    POST("no_commit",P11_COMMIT,0),{"wait",P11_WAIT,0,2,0},
#if P11_TICK_NS>1
    INIT("inexact",P11_ARGUMENT,0),PRE("overflow_ticks",P11_CLOCK,1)
#else
    PRE("overflow_ticks",P11_LATE,0)
#endif
};
int main(int argc,char **argv)
{
    timing=argc==3&&!strcmp(argv[2],"--timing");
    trace=argc==3&&!strcmp(argv[2],"--states");
    if(argc!=2&&!timing&&!trace)return 2;
    if(trace&&(strncmp(argv[1],"tilt",4)||!trajectory11_open()))return 2;
    scenario=argv[1];
    const Expected *x=NULL;
    for(unsigned i=0;i<sizeof cases/sizeof cases[0];i++){
        if(AT("--cases"))puts(cases[i].name);
        if(AT(cases[i].name))x=&cases[i];
    }
    if(AT("--cases"))return 0;
    if(!x||(timing&&x->status!=P11_DONE))return 2;
    bool warm=AT("warm")||AT("old_image")||AT("epoch_reuse")||AT("missing_epoch");
    config=P11Plan{.epoch=12,.previous_epoch=warm?11u:0u,.profile=610,
                     .frames=x->committed==400u?400u:3u,.release_ns=base,.warm_restart=warm};
    if(AT("zero"))config.frames=0;
    if(AT("negative_release"))config.release_ns=-1;
    if(AT("epoch_reuse"))config.epoch=config.previous_epoch;
    if(AT("missing_epoch"))config.previous_epoch=0;
    if(AT("overflow_release"))config.release_ns=INT64_MAX;
    if(AT("too_many"))config.frames=40001;
    if(AT("inexact"))config.release_ns++;
    mission_case=!strncmp(scenario,"tilt",4);
    if(mission_case){
        config.frames=M11_FRAMES;
        config.profile=P11_PROFILE_NOMINAL;
        if(AT("tilt_air")||AT("tilt_air_late"))config.profile=P11_PROFILE_AIR;
        if(AT("tilt_turn"))config.profile=P11_PROFILE_TURN;
        if(AT("tilt_retain"))config.profile=P11_PROFILE_RETAIN;
        if(AT("tilt_no_exit"))config.profile=P11_PROFILE_NO_EXIT;
        if(AT("tilt_height"))config.profile=P11_PROFILE_HEIGHT;
        if(AT("tilt_height_all"))config.profile=P11_PROFILE_HEIGHT_ALL;
        if(AT("tilt_jam"))config.profile=P11_PROFILE_JAM;
        if(AT("tilt_loss"))config.profile=P11_PROFILE_LOSS;
        if(AT("tilt_supply")||AT("tilt_supply_late")||!strncmp(scenario,"tilt_checked",12))
            config.profile=P11_PROFILE_SUPPLY;
        if(AT("tilt_pair"))config.profile=P11_PROFILE_PAIR;
        if(AT("tilt_silent"))config.profile=P11_PROFILE_SILENT;
        delegate=p11_mission(&mission);
    }else delegate=p11_sil(&images);
    P11Application a=delegate;
    a.initialize=init;
    a.prepare=prepare;
    a.commit=commit;
    if(AT("missing_callback"))a.discard=NULL;
    bool checked=!strncmp(scenario,"tilt_checked",12)||AT("missing_frame")||AT("missing_point");
    bool started=checked?p11_install_checked(&config,&a,second_clock):p11_install(&config,&a);
    assert(!p11_install(&config,&a));
    if(started){assert(entry&&p11_review().status==P11_READY);entry();}
    P11Review r=p11_review();
    if(r.status!=x->status||r.cause!=x->cause||r.committed!=x->committed||
       r.discarded!=x->discarded){
        fprintf(stderr,"Unexpected %s status=%u cause=%u committed=%u discarded=%u\n",
                scenario,r.status,r.cause,r.committed,r.discarded);
        return 1;
    }
    assert(sends==r.diagnostics&&stops==(unsigned)started&&r.hm_failures==(unsigned)AT("hm_failed"));
    assert(reports==(unsigned)(started&&r.status!=P11_DONE));
    if(started&&mission_case){
        const M11Run *s=p11_live(&mission);
        assert(s&&s->next==r.committed&&!pending());
        if(r.status!=P11_DONE&&!r.failed_after_commit)assert(!memcmp(s,&mission_saved,sizeof mission_saved));
        if(AT("tilt_checked"))assert(r.checked==M11_FRAMES*5&&r.point==P11_AFTER&&
           !r.failed_after_commit&&s->supply_lost==1&&first_loss==7608u&&s->last.phase==M11_FINAL);
        if(AT("tilt_checked_pre"))assert(!s->supply_lost&&s->missing_current[0]==2&&
           r.point==P11_BEFORE&&!r.failed_after_commit&&r.diagnostics==7609&&r.checked==7608*5+4);
        if(AT("tilt_checked_post"))assert(s->supply_lost==1&&first_loss==7608u&&
           r.point==P11_AFTER&&r.failed_after_commit&&r.diagnostics==7609&&r.checked==7609*5);
        if(AT("tilt_turn"))assert(s->last.phase==M11_FINAL&&s->plant.body.p[1]<-849.&&
           s->plant.body.p[1]>-850.&&s->last.cross_track<.2&&s->last.cross_track>-.2);
        if(AT("tilt_retain"))assert(s->holding&&s->last.phase==M11_RETAIN&&s->governed>0&&
           s->withheld_mps<.1&&s->plant.body.p[2]<-2.1&&s->plant.body.p[2]>-2.2);
        if(AT("tilt_no_exit"))assert(mission.image[1u-mission.active].terminal==M11_NO_EXIT);
        if(AT("tilt_height"))assert(s->last.shared_down==7u&&s->last.phase==M11_FINAL);
        if(AT("tilt_height_all"))assert(mission.image[1u-mission.active].terminal==M11_VERTICAL);
        if(AT("tilt_pair"))assert(mission.image[1u-mission.active].terminal==M11_NO_EXIT);
        if(AT("tilt_jam"))assert(s->fixed&&s->jammed==1&&s->last.phase==M11_FIXED);
        if(AT("tilt_loss"))assert(s->diverted&&s->failed==1&&s->last.phase==M11_FORWARD);
        if(AT("tilt_supply"))assert(first_loss==7608u&&s->supply_lost==1&&s->last.phase==M11_FINAL);
        if(AT("tilt_silent"))assert(first_loss>19300u&&first_loss<19500u&&s->last.phase==M11_FINAL);
        if(AT("tilt_air_late"))assert(!s->air_flags&&!s->aborted&&r.diagnostics==7601);
        if(AT("tilt_supply_late"))assert(!s->supply_lost&&s->missing_current[0]==2&&r.diagnostics==7609);
        if(AT("tilt_late"))assert(s->last.phase==M11_OUTBOUND&&r.diagnostics==9801);
        if(AT("tilt"))assert(!s->aborted&&s->last.phase==M11_FINAL&&
           s->plant.body.p[2]<-1.95&&s->plant.body.p[2]>-2.15);
        if(AT("tilt_air"))assert(s->aborted&&s->abort_frame==7600u&&
           s->plant.body.p[2]<-11.9&&s->plant.body.p[2]>-12.1);
    }else if(started){
        const T10Run *s=s11_current(&images);
        assert(s&&s->sink.committed==r.committed&&!s11_pending(&images));
        if(r.status==P11_WAIT)assert(r.failed_after_commit==1);
        if(r.status!=P11_DONE&&!r.failed_after_commit)
            assert(!memcmp(s,&snapshot,sizeof snapshot));
        if(r.committed==400)assert(s->plant.body.p[2]<-.1&&s->plant.body.p[2]>-.9);
    }
    if(AT("finish_slow")||AT("clock_empty_finish"))assert(r.diagnostics==2&&r.committed==1);
    if(timing)host_report11(scenario,(unsigned)P11_FAMILY_ID,r.committed);
    if(trace&&fflush(stdout))return 4;
    fprintf(trace?stderr:stdout,"PASS %s fixture=%u committed=%u discarded=%u hm=%u status=%u cause=%u diagnostics=%u "
           "checked=%u after_commit=%u signature=%016" PRIx64 "\n",
           scenario,(unsigned)P11_FAMILY_ID,r.committed,r.discarded,reports,r.status,r.cause,
           r.diagnostics,r.checked,r.failed_after_commit,signature);
    return 0;
}
