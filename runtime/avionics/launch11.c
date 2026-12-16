/* SPDX-License-Identifier: GPL-3.0-or-later
 * Checked application entry for the partition SIL. The normalized schedule
 * supplies build-time constants. This does not generate vendor OS tables. */
#include "launch11.h"
#include "binding11.h"
#include <limits.h>

#if !defined(P11_REVIEW_MAJOR_NS) || !defined(P11_REVIEW_PHASE_NS) || !defined(P11_REVIEW_CLOCK_ERROR_NS)
#error P11_REVIEW_SCHEDULE_REQUIRED
#endif
_Static_assert(P11_REVIEW_MAJOR_NS>=L11_PERIOD_NS&&P11_REVIEW_MAJOR_NS<=1000000000&&
               P11_REVIEW_MAJOR_NS%L11_PERIOD_NS==0,"P11_REVIEW_MAJOR_NS");
_Static_assert(P11_REVIEW_PHASE_NS>=0&&P11_REVIEW_PHASE_NS<=L11_PERIOD_NS-L11_FINISH_NS&&
               P11_REVIEW_PHASE_NS%P11_TICK_NS==0,"P11_REVIEW_PHASE_NS");
_Static_assert(P11_REVIEW_CLOCK_ERROR_NS>=0&&P11_REVIEW_CLOCK_ERROR_NS<=P11_UNCERTAINTY_NS,
               "P11_REVIEW_CLOCK_ERROR_NS");

static P11BootReview boot={.status=P11_BOOT_IDLE,.reserve=UINT_MAX,.due_ns=-1};
P11BootReview p11_boot_review(void){return boot;}
static unsigned finish(unsigned status)
{
    boot.status=status;
    return status;
}
unsigned p11_launch(const P11Launch *request,P11Images *images)
{
    if(boot.status!=P11_BOOT_IDLE||p11_review().status!=P11_IDLE)return P11_BOOT_REPEAT;
    boot.status=P11_BOOT_BUSY;
    if(!request||!images)return finish(P11_BOOT_ARGUMENT);
    const P11Launch r=*request;
    bool hover=r.profile==P11_PROFILE_HOVER;
    bool available=hover||(r.profile>=P11_PROFILE_NOMINAL&&r.profile<=P11_PROFILE_NO_EXIT);
#ifdef P11_ENABLE_BENCH12
    bool bench=r.profile>=A12_FIRST_PROFILE&&r.profile-A12_FIRST_PROFILE<s12_count();
    if(bench){
        S12Case scenario;
        available=s12_lookup(s12_name(r.profile-A12_FIRST_PROFILE),&scenario)&&r.frames>scenario.onset;
    }
#endif
    if(!r.owner||!r.frames||r.frames>M11_FRAMES||r.counter==UINT_MAX||
       !available||
       r.warm!=(r.counter!=0)||!r.bank||!r.advance||!r.store||!r.witness)
        return finish(P11_BOOT_ARGUMENT);

    /* The expected release must come from the caller's module schedule.
     * Agreement here cannot prove the actual time of first dispatch. */
    if(r.slot>=P11_REVIEW_MAJOR_NS/L11_PERIOD_NS||r.major_origin_ns<0||
       r.major_origin_ns%P11_TICK_NS)return finish(P11_BOOT_SCHEDULE);
    const int64_t offset=P11_REVIEW_PHASE_NS+(int64_t)r.slot*L11_PERIOD_NS;
    const int64_t horizon=(int64_t)r.frames*L11_PERIOD_NS;
    if(r.major_origin_ns>INT64_MAX-offset-horizon)return finish(P11_BOOT_SCHEDULE);
    boot.due_ns=r.major_origin_ns+offset;
    if(r.scheduled_release_ns!=boot.due_ns)return finish(P11_BOOT_SCHEDULE);

    P11Plan p={.profile=r.profile,.frames=r.frames,.warm_restart=r.warm,.release_ns=boot.due_ns};
    boot.reserve=e11_reserve(&p,r.bank,r.owner,r.counter,E11_BYTES,r.advance,r.store);
    if(boot.reserve!=E11_OK)return finish(P11_BOOT_JOURNAL);
    boot.epoch=p.epoch;
    P11Application app;
#ifdef P11_ENABLE_BENCH12
    if(bench){
        app=a12_application(&images->bench);
    }else
#endif
    {
        app=hover?p11_sil(&images->hover):p11_mission(&images->tilt);
    }
    /* NORMAL may dispatch the periodic process without returning here.
     * Record the reserved epoch first. Inspect P11Review for execution. */
    if(!p11_install_checked(&p,&app,r.witness))return finish(P11_BOOT_INSTALL);
    return finish(P11_BOOT_STARTED);
}
