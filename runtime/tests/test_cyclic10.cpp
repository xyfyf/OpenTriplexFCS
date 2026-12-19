/* SPDX-License-Identifier: GPL-3.0-or-later
 * Deterministic clock inputs. The actual host simulation runs synchronously. */
#include "cyclic10.h"
#include "triplex10.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#ifdef NDEBUG
#error Test assertions required
#endif

typedef struct {
    uint64_t at[5];
    unsigned reads;
} Clock;

static uint64_t read_clock(void *ctx)
{
    auto *c=static_cast<Clock *>(ctx);
    assert(c && c->reads<5u);
    return c->at[c->reads++];
}

static Cy10 s;
static unsigned calls, order;
static int ok(unsigned frame)
{
    assert(frame==s.next);
    calls++;
    return 0;
}

static int fail(unsigned frame)
{
    (void)ok(frame);
    return -7;
}

static int fail_last(unsigned frame)
{
    return frame==19u ? fail(frame) : ok(frame);
}

static int nest(unsigned frame)
{
    Clock c={};
    assert(!cy10_bind(&s,NULL,NULL));
    assert(cy10_run(&s,frame,0,read_clock,&c,ok)==CY10_REENTRY);
    assert(c.reads==0u);
    return 0;
}

static uint64_t nested_clock(void *context)
{
    (void)context;
    (void)nest(s.next);
    return 0;
}

static Clock plan(unsigned k)
{
    uint64_t r=(uint64_t)k*CY10_FRAME_US;
    return Clock{{r+10u,r+1210u,r+1290u,r+1390u,r+1400u},0u};
}

static void startup(unsigned n, int (*service20)(unsigned), int (*service100)(unsigned))
{
    cy10_reset(&s);
    assert(cy10_bind(&s,service20,service100));
    calls=0;
    for (unsigned k=0; k<n; ++k) {
        Clock c=plan(k);
        assert(cy10_run(&s,k,(uint64_t)k*CY10_FRAME_US,read_clock,&c,ok)==CY10_OK);
    }
}

static void stopped(unsigned expected, unsigned task)
{
    Clock test=plan(s.next);
    unsigned count=calls;
    assert(s.reason==expected && s.failed_task==task && s.latched && !s.busy);
    assert(cy10_run(&s,s.next,s.next_release_us,read_clock,&test,ok)==expected);
    assert(!test.reads && calls==count && !cy10_bind(&s,NULL,NULL));
}

static void reject_cases(void)
{
    Clock c=plan(0);
    cy10_reset(NULL);
    assert(cy10_run(NULL,0,0,read_clock,&c,ok)==CY10_ARGUMENT);
    s=Cy10{};
    assert(cy10_run(&s,0,0,read_clock,&c,ok)==CY10_ARGUMENT);
    stopped(CY10_ARGUMENT,CY10_FRAME);
    startup(0,NULL,NULL);
    assert(cy10_run(&s,0,0,NULL,&c,ok)==CY10_ARGUMENT);
    stopped(CY10_ARGUMENT,CY10_FRAME);
    startup(0,NULL,NULL);
    assert(cy10_run(&s,0,0,read_clock,&c,NULL)==CY10_ARGUMENT);
    stopped(CY10_ARGUMENT,CY10_FRAME);
    startup(0,NULL,NULL);
    assert(cy10_run(&s,UINT_MAX,0,read_clock,&c,ok)==CY10_RANGE);
    startup(0,NULL,NULL);
    assert(cy10_run(&s,0,UINT64_MAX-1u,read_clock,&c,ok)==CY10_RANGE);
    assert(!c.reads);
    for (unsigned j=0; j<2u; ++j) {
        startup(1,NULL,NULL);
        assert(cy10_run(&s,2u*j,5000u,read_clock,&c,ok)==CY10_SEQUENCE);
        assert(s.next==1u && s.failed_frame==2u*j && calls==1u);
        stopped(CY10_SEQUENCE,CY10_FRAME);
    }
    startup(1,NULL,NULL);
    assert(cy10_run(&s,1,5001u,read_clock,&c,ok)==CY10_RELEASE);
    stopped(CY10_RELEASE,CY10_FRAME);
    assert(!c.reads);
    startup(0,NULL,NULL);
    assert(cy10_run(&s,0,11u,read_clock,&c,ok)==CY10_EARLY);
    stopped(CY10_EARLY,CY10_FRAME);
    startup(0,NULL,NULL);
    c=plan(0); c.at[0]=251u;
    assert(cy10_run(&s,0,0,read_clock,&c,ok)==CY10_LATE && !calls);
    stopped(CY10_LATE,CY10_FRAME);
    startup(0,NULL,NULL);
    c=plan(0); c.at[0]=UINT64_MAX;
    assert(cy10_run(&s,0,0,read_clock,&c,ok)==CY10_CLOCK);
    stopped(CY10_CLOCK,CY10_FRAME);
    startup(0,NULL,NULL);
    c=plan(0); c.at[1]=9u;
    assert(cy10_run(&s,0,0,read_clock,&c,ok)==CY10_CLOCK);
    stopped(CY10_CLOCK,CY10_COMPUTE);
    startup(1,NULL,NULL);
    c=plan(1); c.at[0]=100u;
    assert(cy10_run(&s,1,5000u,read_clock,&c,ok)==CY10_CLOCK);
    stopped(CY10_CLOCK,CY10_FRAME);
    startup(0,NULL,NULL);
    c=plan(0);
    assert(cy10_run(&s,0,0,read_clock,&c,nest)==CY10_REENTRY);
    stopped(CY10_REENTRY,CY10_FRAME);
    startup(0,NULL,NULL);
    assert(cy10_run(&s,0,0,nested_clock,NULL,ok)==CY10_REENTRY);
    stopped(CY10_REENTRY,CY10_FRAME);
    startup(0,NULL,NULL);
    c=plan(0);
    assert(cy10_run(&s,0,0,read_clock,&c,fail)==CY10_TASK);
    assert(s.task_code==-7 && !s.next);
    stopped(CY10_TASK,CY10_COMPUTE);
}

/* Deadlines are exclusive. Start jitter and individual budgets are inclusive. */
static void timing_cases(void)
{
    Clock c={{250u,3750u,4999u,0u,0u},0u};
    startup(0,NULL,NULL);
    assert(cy10_run(&s,0,0,read_clock,&c,ok)==CY10_OK && c.reads==3u);
    assert(s.peak_us==4999u && s.peak_compute_us==3500u && s.peak_late_us==250u);
    assert(!cy10_bind(&s,ok,ok));
    startup(20,NULL,NULL);
    assert(calls==20u && s.major_count==1u && !s.service20_count && !s.service100_count);
    startup(0,NULL,NULL);
    c=plan(0); c.at[1]=3511u;
    assert(cy10_run(&s,0,0,read_clock,&c,ok)==CY10_BUDGET);
    stopped(CY10_BUDGET,CY10_COMPUTE);
    startup(0,NULL,NULL);
    c=plan(0); c.at[1]=5000u;
    assert(cy10_run(&s,0,0,read_clock,&c,ok)==CY10_DEADLINE);
    stopped(CY10_DEADLINE,CY10_COMPUTE);
    for (unsigned i=0; i<5u; ++i) {
        const unsigned code[]={CY10_BUDGET,CY10_BUDGET,CY10_TASK,CY10_TASK,CY10_DEADLINE};
        const unsigned task[]={CY10_SERVICE20,CY10_SERVICE100,CY10_SERVICE20,
                               CY10_SERVICE100,CY10_FRAME};
        startup(19u,i==2u?fail_last:ok,i==3u?fail_last:ok);
        c=plan(19u);
        if (i==0u) c.at[2]=c.at[1]+451u;
        if (i==1u) c.at[3]=c.at[2]+451u;
        if (i==4u) c.at[4]=100000u;
        assert(cy10_run(&s,19u,95000u,read_clock,&c,ok)==code[i]);
        assert(s.next==19u && !s.major_count && s.service20_count==4u && !s.service100_count);
        assert(s.next_release_us==95000u && s.failed_frame==19u);
        stopped(code[i],task[i]);
    }
    startup(19u,ok,ok);
    c=Clock{{95250u,98750u,99200u,99650u,99999u},0u};
    assert(cy10_run(&s,19u,95000u,read_clock,&c,ok)==CY10_OK);
    assert(s.service20_count==5u && s.service100_count==1u && s.major_count==1u);
    assert(s.peak_service20_us==450u && s.peak_service100_us==450u);
    startup(20u,NULL,ok);
    assert(calls==21u && !s.service20_count && s.service100_count==1u);
}

static int health(unsigned frame)
{
    assert(frame%4u==3u && order==0u);
    order=1u;
    return t10_report();
}

static int end_major(unsigned frame)
{
    assert(frame%20u==19u && order==1u);
    order=2u;
    return t10_report();
}

static void integration(void)
{
    t10_reset();
    cy10_reset(&s);
    assert(cy10_bind(&s,health,end_major));
    const uint64_t epoch=UINT64_C(4294967196);
    for (unsigned k=0; k<1000u; ++k) {
        Clock c=plan(k);
        for (unsigned n=0; n<5u; ++n) c.at[n]+=epoch;
        order=0u;
        assert(cy10_run(&s,k,epoch+(uint64_t)k*CY10_FRAME_US,read_clock,&c,t10_tick)==CY10_OK);
        assert(order==(k%20u==19u?2u:k%4u==3u?1u:0u));
        assert(c.reads==3u+order && s.next==k+1u);
    }
    assert(s.major_count==50u && s.service20_count==250u && s.service100_count==50u);
    assert(s.peak_compute_us==1200u && s.peak_us==1400u && s.peak_late_us==10u);
    assert(s.next_release_us==epoch+UINT64_C(5000000));
    assert(!s.latched && t10_report()==0);
    puts("cyclic10: 1000 simulated frames, 250 / 50 services, 50 major frames, virtual clock");
}

int main(void)
{
    reject_cases();
    timing_cases();
    integration();
    return 0;
}
