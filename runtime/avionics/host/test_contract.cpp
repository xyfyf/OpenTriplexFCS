/* One process image per case. No OS scheduler or wall clock is involved. */
#include "mock_apex.h"
#include "apex10.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if(!(x)) { fprintf(stderr,"contract:%d: %s\n",__LINE__,#x); exit(2); } } while(0)
static const int64_t release=INT64_C(1000000000);
static const char *scenario;
static unsigned phase,clocks,waits,stops;
static void (*entry)(void);
static bool event(const char *kind) { return strcmp(scenario,kind)==0; }

#ifndef T10_LINK_APPLICATION
static unsigned resets,ticks,reports;
extern "C" void t10_reset(void)
{
    CHECK(!phase && !resets);
    resets++;
}
extern "C" int t10_tick(unsigned frame)
{
    CHECK(resets==1u && phase==3u && frame==ticks && frame==waits);
    ticks++;
    return event("callback") && frame==1u?71:0;
}
extern "C" int t10_report(void)
{
    CHECK(ticks==3u && !reports);
    reports++;
    return event("report")?72:0;
}
#endif

void CREATE_PROCESS(PROCESS_ATTRIBUTE_TYPE *a,PROCESS_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    CHECK(phase==0u && a && a->ENTRY_POINT && !strcmp(a->NAME,"T10_SIL"));
    CHECK(a->PERIOD==5000000 && a->TIME_CAPACITY==3500000 && a->DEADLINE==HARD);
    CHECK(a->STACK_SIZE==T10_STACK_SIZE && a->BASE_PRIORITY==T10_PRIORITY);
    phase=1u;
    entry=a->ENTRY_POINT;
    *id=13u;
    *rc=event("create")?INVALID_MODE:NO_ERROR;
}
void START(PROCESS_ID_TYPE id,RETURN_CODE_TYPE *rc)
{
    CHECK(phase==1u && id==13u);
    phase=2u;
    *rc=event("start")?INVALID_MODE:NO_ERROR;
}
void SET_PARTITION_MODE(OPERATING_MODE_TYPE mode,RETURN_CODE_TYPE *rc)
{
    CHECK(phase==2u && mode==NORMAL);
    phase=3u;
    *rc=event("mode")?INVALID_MODE:NO_ERROR;
}
void GET_TIME(SYSTEM_TIME_TYPE *time,RETURN_CODE_TYPE *rc)
{
    unsigned count=clocks++;
    CHECK(phase==3u && count/2u==waits && !stops);
    int64_t due=release+(int64_t)waits*INT64_C(5000000);
    *rc=NO_ERROR;
    *time=due+(count%2u?1200000:100000);
    if(event("first_late") && !count) *time=due+500000;
    if(event("last_start") && count==2u) *time=due+499999;
    if(event("last_finish") && count==3u) *time=due+3499999;
    if(event("early") && count==2u) *time=due-1;
    if(event("late") && count==2u) *time=due+500000;
    if(event("skip") && count==2u) *time=due+5000000;
    if(event("overrun") && count==3u) *time=due+3500000;
    if(event("rewind") && count==3u) *time=due+99999;
    if(event("rewind_wait") && count==2u) *time=release;
    if(event("negative") && count==2u) *time=-1;
    if((event("clock") && count==2u) || (event("finish_clock") && count==3u)) *rc=INVALID_MODE;
}
void PERIODIC_WAIT(RETURN_CODE_TYPE *rc)
{
    CHECK(phase==3u && clocks==2u*(waits+1u) && !stops);
    waits++;
    *rc=event("wait")?TIMED_OUT:NO_ERROR;
}
void STOP_SELF(void)
{
    CHECK(phase==3u && !stops);
    stops=1u;
}
typedef struct {
    const char *name;
    enum T10ApexStatus status;
    unsigned calls,complete,phase;
} Case;
static const Case cases[]={
#ifdef T10_LINK_APPLICATION
    {"application", A10_DONE,400,400,3}
#else
    {"nominal", A10_DONE,3,3,3},
    {"last_start", A10_DONE,3,3,3}, {"last_finish", A10_DONE,3,3,3},
    {"zero", A10_ARGUMENT,0,0,0}, {"many", A10_ARGUMENT,0,0,0},
    {"overflow", A10_ARGUMENT,0,0,0}, {"negative_release", A10_ARGUMENT,0,0,0},
    {"create", A10_CREATE,0,0,1}, {"start", A10_START,0,0,2},
    {"mode", A10_MODE,0,0,3}, {"clock", A10_CLOCK,1,1,3},
    {"finish_clock", A10_CLOCK,2,1,3}, {"negative", A10_CLOCK,1,1,3},
    {"first_late", A10_LATE,0,0,3}, {"early", A10_EARLY,1,1,3},
    {"late", A10_LATE,1,1,3}, {"skip", A10_LATE,1,1,3},
    {"rewind", A10_REWIND,2,1,3}, {"rewind_wait", A10_REWIND,1,1,3},
    {"overrun", A10_OVERRUN,2,1,3}, {"wait", A10_WAIT,1,1,3},
    {"callback", A10_CALLBACK,2,1,3}, {"report", A10_REPORT,3,2,3}
#endif
};

int main(int argc,char **argv)
{
    CHECK(argc==2);
    scenario=argv[1];
    const Case *expect=NULL;
    for(size_t i=0;i<sizeof cases/sizeof cases[0];i++)
        if(event(cases[i].name)) expect=&cases[i];
    CHECK(expect && t10_apex_review().status==A10_COLD);
    int64_t base=event("overflow")?INT64_MAX:event("negative_release")?-1:release;
    unsigned n=event("application")?400u:event("zero")?0u:event("many")?100001u:3u;
    bool armed=t10_apex_install(base,n);
    CHECK(phase==expect->phase);
    CHECK(!t10_apex_install(base,n));
    if(armed) {
        CHECK(entry && phase==3u && t10_apex_review().status==A10_ARMED);
        entry();
        CHECK(stops==1u);
    } else CHECK(!stops && !clocks && !waits);
    T10ApexReview r=t10_apex_review();
    CHECK(r.status==expect->status && r.calls==expect->calls && r.completed==expect->complete);
    if(r.status==A10_DONE) CHECK(waits+1u==n && clocks==2u*n);
    if(event("last_start")) CHECK(r.peak_start_offset_ns==499999);
    if(event("last_finish")) CHECK(r.peak_completion_offset_ns==3499999);
    if(event("overrun")) CHECK(r.peak_completion_offset_ns==3500000);
#ifndef T10_LINK_APPLICATION
    CHECK(ticks==r.calls && reports==(unsigned)(ticks==3u));
    CHECK(r.callback_result==(event("callback")?71:event("report")?72:0));
#endif
    printf("PASS %s calls=%u complete=%u waits=%u scripted_peak_end_ns=%" PRId64 "\n",
           scenario,r.calls,r.completed,waits,r.peak_completion_offset_ns);
    return 0;
}
