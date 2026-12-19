/* SPDX-License-Identifier: GPL-3.0-or-later
 * Fixed-phase synchronous host executive. No waiting and no catch-up frames. */
#include "cyclic10.h"
#include <limits.h>

#define CY10_TAG UINT32_C(0x43593130)
enum { RUN20 = 1, RUN100 = 2 };
static const uint8_t schedule[CY10_MAJOR_FRAMES] = {
    0,0,0,RUN20, 0,0,0,RUN20, 0,0,0,RUN20, 0,0,0,RUN20, 0,0,0,RUN20|RUN100
};
static_assert(CY10_FRAME_US*CY10_MAJOR_FRAMES==100000, "major frame drift");
static_assert(CY10_LATE_US+CY10_COMPUTE_US+2*CY10_SERVICE_US<CY10_FRAME_US,
               "no scheduling margin");

void cy10_reset(Cy10 *s)
{
    if (s) *s=Cy10{.tag=CY10_TAG};
}

bool cy10_bind(Cy10 *s, int (*service20ms)(unsigned), int (*service100ms)(unsigned))
{
    if (!s || s->tag!=CY10_TAG || s->busy || s->latched || s->next!=0u)
        return false;
    s->service20ms=service20ms;
    s->service100ms=service100ms;
    return true;
}

static unsigned stop(Cy10 *s, unsigned frame, unsigned task, unsigned reason)
{
    if (!s->latched) {
        s->latched=true;
        s->failed_frame=frame;
        s->failed_task=task;
        s->reason=reason;
    }
    return s->reason;
}

static void peak(uint64_t *high, uint64_t value)
{
    if (value>*high) *high=value;
}

typedef struct {
    Cy10 *s;
    unsigned frame;
    uint64_t release;
    uint64_t (*clock)(void *);
    void *context;
} Dispatch;

/* Even the time callback can reenter. Never clear a nested fault. */
static bool sample(const Dispatch *run, unsigned task)
{
    Cy10 *s=run->s;
    uint64_t now=run->clock(run->context);
    if (s->latched) return false;
    if (now==UINT64_MAX || now<s->last_clock_us) {
        stop(s,run->frame,task,CY10_CLOCK);
        return false;
    }
    if (now<run->release) {
        stop(s,run->frame,task,CY10_EARLY);
        return false;
    }
    s->last_clock_us=now;
    s->elapsed_us=now-run->release;
    peak(&s->peak_us,s->elapsed_us);
    return true;
}

static bool dispatch(const Dispatch *run, int (*fn)(unsigned), unsigned task,
                     unsigned budget, uint64_t *duration, uint64_t *maximum)
{
    Cy10 *s=run->s;
    uint64_t before=s->last_clock_us;
    int rc=fn(run->frame);
    if (s->latched) return false;
    s->task_code=rc;
    if (!sample(run,task)) return false;
    *duration=s->last_clock_us-before;
    peak(maximum,*duration);
    if (rc!=0) stop(s,run->frame,task,CY10_TASK);
    else if (s->elapsed_us>=CY10_FRAME_US) stop(s,run->frame,task,CY10_DEADLINE);
    else if (*duration>budget) stop(s,run->frame,task,CY10_BUDGET);
    return !s->latched;
}

unsigned cy10_run(Cy10 *s, unsigned frame, uint64_t release_us,
                  uint64_t (*clock_us)(void *), void *clock_ctx,
                  int (*compute)(unsigned))
{
    if (!s) return CY10_ARGUMENT;
    if (s->latched) return s->reason;
    if (s->busy) return stop(s,frame,CY10_FRAME,CY10_REENTRY);
    if (s->tag!=CY10_TAG || !clock_us || !compute)
        return stop(s,frame,CY10_FRAME,CY10_ARGUMENT);
    if (frame==UINT_MAX || release_us>UINT64_MAX-CY10_FRAME_US)
        return stop(s,frame,CY10_FRAME,CY10_RANGE);
    if (frame!=s->next) return stop(s,frame,CY10_FRAME,CY10_SEQUENCE);
    if (frame!=0u && release_us!=s->next_release_us)
        return stop(s,frame,CY10_FRAME,CY10_RELEASE);

    s->busy=true;
    s->elapsed_us=0;
    s->late_us=0;
    s->compute_us=0;
    s->service20_us=0;
    s->service100_us=0;
    s->task_code=0;
    const Dispatch run={s,frame,release_us,clock_us,clock_ctx};
    const unsigned phase=frame%CY10_MAJOR_FRAMES;
    const bool do20=(schedule[phase]&RUN20)!=0u && s->service20ms;
    const bool do100=(schedule[phase]&RUN100)!=0u && s->service100ms;
    if (!sample(&run,CY10_FRAME)) goto finish;
    s->late_us=s->elapsed_us;
    peak(&s->peak_late_us,s->late_us);
    if (s->late_us>CY10_LATE_US) {
        stop(s,frame,CY10_FRAME,CY10_LATE);
        goto finish;
    }
    if (!dispatch(&run,compute,CY10_COMPUTE,CY10_COMPUTE_US,
                  &s->compute_us,&s->peak_compute_us)) goto finish;
    if (do20 && !dispatch(&run,s->service20ms,CY10_SERVICE20,CY10_SERVICE_US,
                          &s->service20_us,&s->peak_service20_us)) goto finish;
    if (do100 && !dispatch(&run,s->service100ms,CY10_SERVICE100,CY10_SERVICE_US,
                           &s->service100_us,&s->peak_service100_us)) goto finish;
    if (!sample(&run,CY10_FRAME)) goto finish;
    if (s->elapsed_us>=CY10_FRAME_US) {
        stop(s,frame,CY10_FRAME,CY10_DEADLINE);
        goto finish;
    }

    /* Only the counters and release schedule are transactional. A late
     * callback may already have changed its own in-memory simulation. */
    if (do20) s->service20_count++;
    if (do100) s->service100_count++;
    if (phase==CY10_MAJOR_FRAMES-1u) s->major_count++;
    s->next_release_us=release_us+CY10_FRAME_US;
    s->next++;
finish:
    s->busy=false;
    return s->reason;
}
