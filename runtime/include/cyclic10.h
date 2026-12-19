/* SPDX-License-Identifier: GPL-3.0-or-later
 * Single-owner synchronous SIL dispatcher. The caller supplies time and work.
 * No timer, interrupt, hardware or operating-system dependency. */
#ifndef T10_CYCLIC10_H
#define T10_CYCLIC10_H
#include <stdbool.h>
#include <stdint.h>

enum {
    CY10_FRAME_US = 5000, CY10_MAJOR_FRAMES = 20, CY10_LATE_US = 250,
    CY10_COMPUTE_US = 3500, CY10_SERVICE_US = 450
};
enum Cy10Reason {
    CY10_OK, CY10_ARGUMENT, CY10_SEQUENCE, CY10_RELEASE, CY10_EARLY,
    CY10_LATE, CY10_CLOCK, CY10_BUDGET, CY10_DEADLINE, CY10_REENTRY,
    CY10_TASK, CY10_RANGE
};
enum Cy10Task { CY10_FRAME, CY10_COMPUTE, CY10_SERVICE20, CY10_SERVICE100 };

typedef struct {
    unsigned next, major_count, service20_count, service100_count;
    unsigned reason, failed_frame, failed_task;
    int task_code;
    uint64_t next_release_us, last_clock_us;
    uint64_t late_us, compute_us, service20_us, service100_us, elapsed_us;
    uint64_t peak_us, peak_compute_us, peak_late_us;
    uint64_t peak_service20_us, peak_service100_us;
    int (*service20ms)(unsigned);
    int (*service100ms)(unsigned);
    uint32_t tag;
    bool busy, latched;
} Cy10;

/* Bind once before the first frame, if desired. NULL disables a service.
 * Phases are zero-based. 20 ms at 3,7,11,15,19 and 100 ms at 19. */
#ifdef __cplusplus
extern "C" {
#endif
void cy10_reset(Cy10 *s);
bool cy10_bind(Cy10 *s, int (*service20ms)(unsigned), int (*service100ms)(unsigned));
/* release_us is the planned absolute timestamp. clock_us returns monotonic
 * microseconds on the same time base. UINT64_MAX indicates a failed reading.
 * Only a result of CY10_OK counts as a completed frame. */
unsigned cy10_run(Cy10 *s, unsigned frame, uint64_t release_us,
                  uint64_t (*clock_us)(void *), void *clock_ctx,
                  int (*compute)(unsigned));
#ifdef __cplusplus
}
#endif
#endif
