/* T10 offline simulation harness. These types and entry points are local. */
#ifndef T10_APEX_H
#define T10_APEX_H
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum T10ApexStatus {
    A10_COLD, A10_ARGUMENT, A10_CREATE, A10_START, A10_MODE, A10_ARMED,
    A10_CLOCK, A10_EARLY, A10_LATE, A10_REWIND, A10_OVERRUN,
    A10_WAIT, A10_CALLBACK, A10_REPORT, A10_DONE
};
enum {
    A10_PERIOD_NS=5000000, A10_LATEST_START_NS=500000,
    A10_CAPACITY_NS=3500000, A10_MAX_FRAMES=100000
};
typedef struct {
    enum T10ApexStatus status;
    unsigned calls,completed;
    int callback_result;
    int64_t peak_start_offset_ns,peak_completion_offset_ns;
} T10ApexReview;

/* One initialization per process image. The caller supplies the planned
   first release on the same clock as GET_TIME, never a sampled start time. */
bool t10_apex_install(int64_t first_release_ns,unsigned frames);
T10ApexReview t10_apex_review(void);

#ifdef __cplusplus
}
#endif
#endif
