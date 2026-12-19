/* Optional ARINC 653 Part 1 periodic-process integration source.
   The default build intentionally fails without a real project binding.
   No vendor implementation, platform initialization or actuator I/O here. */
#include "apex10.h"
#if defined(T10_APEX_HOST_TEST) && defined(T10_APEX_BINDING)
#error T10_APEX_MIXED_BINDINGS
#elif defined(T10_APEX_HOST_TEST)
#include "host/mock_apex.h"
#elif defined(T10_APEX_BINDING)
#include T10_APEX_BINDING
#if defined(T10_MOCK_HEADER) || !defined(T10_BINDING_REVIEWED) || T10_BINDING_REVIEWED != 1
#error T10_APEX_UNREVIEWED_BINDING
#endif
#else
#error T10_APEX_PLATFORM_MAPPING_REQUIRED
#endif

#if defined(T10_APEX_HOST_TEST) || defined(T10_APEX_BINDING)
#include <limits.h>
#include <string.h>
#if !defined(T10_PRIORITY) || !defined(T10_STACK_SIZE) || !defined(T10_TIME_IS_NS) || T10_TIME_IS_NS != 1
#error T10_APEX_CONFIGURATION_REQUIRED
#endif
static_assert(sizeof(SYSTEM_TIME_TYPE)==sizeof(int64_t),"confirm 64-bit APEX time");
static_assert((SYSTEM_TIME_TYPE)-1 < (SYSTEM_TIME_TYPE)0,"confirm signed APEX time");

/* The application hooks never receive any platform handles. */
extern "C" void t10_reset(void);
extern "C" int t10_tick(unsigned frame);
extern "C" int t10_report(void);

static T10ApexReview review;
static int64_t origin;
static unsigned requested;

T10ApexReview t10_apex_review(void)
{
    return review;
}
static bool read_clock(int64_t *value)
{
    SYSTEM_TIME_TYPE now=0;
    RETURN_CODE_TYPE rc;
    GET_TIME(&now,&rc);
    if(rc!=NO_ERROR || now<0) {
        review.status=A10_CLOCK;
        return false;
    }
    *value=(int64_t)now;
    return true;
}
static void execute_frames(void)
{
    if(review.status!=A10_ARMED) return;
    int64_t previous=0;
    for(unsigned k=0;k<requested;k++) {
        const int64_t due=origin+(int64_t)k*A10_PERIOD_NS;
        int64_t begin,end;
        if(!read_clock(&begin)) return;
        if(begin<previous) { review.status=A10_REWIND; return; }
        if(begin<due) { review.status=A10_EARLY; return; }
        const int64_t offset=begin-due;
        if(offset>=A10_LATEST_START_NS) { review.status=A10_LATE; return; }
        if(offset>review.peak_start_offset_ns) review.peak_start_offset_ns=offset;
        review.calls++;
        review.callback_result=t10_tick(k);
        if(review.callback_result) { review.status=A10_CALLBACK; return; }
        if(k+1u==requested) {
            review.callback_result=t10_report();
            if(review.callback_result) { review.status=A10_REPORT; return; }
        }
        if(!read_clock(&end)) return;
        if(end<begin) { review.status=A10_REWIND; return; }
        const int64_t elapsed=end-due;
        if(elapsed>review.peak_completion_offset_ns) review.peak_completion_offset_ns=elapsed;
        /* A fault here is retrospective. The SIL callback already ran. */
        if(elapsed>=A10_CAPACITY_NS) { review.status=A10_OVERRUN; return; }
        previous=end;
        review.completed++;
        if(k+1u<requested) {
            RETURN_CODE_TYPE rc;
            PERIODIC_WAIT(&rc);
            if(rc!=NO_ERROR) { review.status=A10_WAIT; return; }
        }
    }
    review.status=A10_DONE;
}
static void periodic_process(void)
{
    execute_frames();
    STOP_SELF();
}

bool t10_apex_install(int64_t first_release_ns,unsigned frames)
{
    if(review.status!=A10_COLD) return false;
    if(!frames || frames>A10_MAX_FRAMES || first_release_ns<0 ||
       first_release_ns>INT64_MAX-(int64_t)frames*A10_PERIOD_NS) {
        review.status=A10_ARGUMENT;
        return false;
    }
    const char name[]="T10_SIL";
    PROCESS_ATTRIBUTE_TYPE a={};
    static_assert(sizeof a.NAME>=sizeof name,"process name storage");
    memcpy(a.NAME,name,sizeof name);
    a.PERIOD=A10_PERIOD_NS;
    a.TIME_CAPACITY=A10_CAPACITY_NS;
    a.ENTRY_POINT=periodic_process;
    a.STACK_SIZE=T10_STACK_SIZE;
    a.BASE_PRIORITY=T10_PRIORITY;
    a.DEADLINE=HARD;
    PROCESS_ID_TYPE id;
    RETURN_CODE_TYPE rc;
    requested=frames;
    origin=first_release_ns;
    t10_reset();
    CREATE_PROCESS(&a,&id,&rc);
    if(rc!=NO_ERROR) { review.status=A10_CREATE; return false; }
    START(id,&rc);
    if(rc!=NO_ERROR) { review.status=A10_START; return false; }
    /* The partition may transfer control without returning from NORMAL. */
    review.status=A10_ARMED;
    SET_PARTITION_MODE(NORMAL,&rc);
    if(rc!=NO_ERROR) { review.status=A10_MODE; return false; }
    return true;
}
#endif
