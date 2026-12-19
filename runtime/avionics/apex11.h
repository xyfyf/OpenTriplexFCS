/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef APEX11_H
#define APEX11_H
#include "link11.h"

#ifdef __cplusplus
extern "C" {
#endif

enum P11Status {
    P11_IDLE, P11_ARGUMENT, P11_CONFIGURATION, P11_PORT, P11_PROCESS,
    P11_START, P11_MODE, P11_READY, P11_CLOCK, P11_EARLY, P11_LATE,
    P11_INPUT, P11_APP, P11_BUDGET, P11_OUTPUT, P11_COMMIT, P11_WAIT,
    P11_DONE, P11_REENTRY, P11_WATCH
};
/* Optional second clock for offline common-timebase experiments. The project
 * must establish a shared epoch and a bound on skew by other means. */
enum P11Point { P11_RELEASE, P11_RECEIVE, P11_COMPUTED, P11_BEFORE, P11_AFTER };
enum P11ClockFailure {
    P11_NO_STAMP=1, P11_STAMP_ID, P11_STAMP_ORDER, P11_CLOCK_SKEW,
    P11_WINDOW, P11_STAMP_AGE, P11_OVERRUN_AFTER
};
enum { P11_UNCERTAINTY_NS=10000, P11_MAX_DIFFERENCE_NS=20000, P11_TAIL_NS=100000 };
typedef struct {
    unsigned epoch, frame, point, source;
    int64_t ns;
} P11Stamp;
typedef bool (*P11Tap)(P11Stamp *stamp);
typedef struct {
    unsigned epoch, previous_epoch, profile, frames;
    int64_t release_ns;
    bool warm_restart;
} P11Plan;
typedef struct {
    unsigned status, cause, prepared, diagnostics, committed, discarded;
    unsigned hm_failures, epoch, frame;
    int64_t peak_start_ns, peak_prepare_ns, peak_finish_ns;
    /* A fault latched with this frame already live, including failed waits. */
    unsigned checked, point, failed_after_commit;
} P11Review;
/* Callbacks must run synchronously on the one owning process. A successful
 * commit has already switched the live image and cannot be undone. A failed
 * commit must leave it unchanged. Discard must tolerate a partial prepare.
 * Recursive entry is a fault. This interface provides no thread exclusion. */
typedef struct {
    void *context;
    bool (*initialize)(void *context,unsigned epoch,unsigned profile);
    bool (*prepare)(void *context,const L11Sample *input,int32_t diagnostic[4]);
    bool (*commit)(void *context,unsigned epoch,unsigned frame);
    void (*discard)(void *context);
} P11Application;
/* One partition process per image. Warm startup needs an epoch obtained
 * outside this volatile image. The owner must outlive the process. */
bool p11_install(const P11Plan *plan,const P11Application *application);
/* The guarded entry must never fall back to the single clock. */
bool p11_install_checked(const P11Plan *plan,const P11Application *application,P11Tap tap);
P11Review p11_review(void);

#ifdef __cplusplus
}
#endif
#endif
