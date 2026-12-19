/* Legacy host sensor records used by frontend_step and gather_snapshot.
 * No controller API or vehicle profile is selected by this header. */
#ifndef T6_FCC_H
#define T6_FCC_H
#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <assert.h> /* C11 spelling of static_assert for C ABI clients. */
#endif

enum { SOURCES = 5, ROTORS = 6 };
typedef struct {
    uint32_t stamp_us;
    float rate[3];        /* body, rad/s */
    float horizon[3];     /* lab attitude observation, rad */
    float accel_up;       /* gravity removed, m/s^2 */
    float alt;            /* relative height observation, m */
    uint32_t alt_stamp_us;
} Sample;

typedef struct {
    uint32_t seq, time_us, config, available;
    float height_ref;
    float actual[ROTORS], limit[ROTORS];
    Sample channel[SOURCES];
} Snapshot;

/* Freeze the in-memory layout expected by the sensor fixtures. These are
 * not serialized wire formats. Unsupported targets must fail at compile time. */
static_assert(sizeof(float) == 4 && sizeof(Sample) == 40 &&
               offsetof(Sample, stamp_us) == 0 && offsetof(Sample, rate) == 4 &&
               offsetof(Sample, horizon) == 16 && offsetof(Sample, accel_up) == 28 &&
               offsetof(Sample, alt) == 32 && offsetof(Sample, alt_stamp_us) == 36,
               "Sample ABI mismatch");
static_assert(sizeof(Snapshot) == 268 && offsetof(Snapshot, seq) == 0 &&
               offsetof(Snapshot, time_us) == 4 && offsetof(Snapshot, config) == 8 &&
               offsetof(Snapshot, available) == 12 && offsetof(Snapshot, height_ref) == 16 &&
               offsetof(Snapshot, actual) == 20 && offsetof(Snapshot, limit) == 44 &&
               offsetof(Snapshot, channel) == 68, "Snapshot ABI mismatch");
#endif
