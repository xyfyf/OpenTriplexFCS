#ifndef T10_ENDPOINT10_H
#define T10_ENDPOINT10_H
#include <stdbool.h>
#include <stdint.h>

/* Virtual endpoints only. No device I/O, on-wire ABI, or physical outputs. */
enum {
    E10_NORMAL = 0, E10_DROP = 1, E10_CORRUPT = 2, E10_REPLAY = 3,
    E10_SPLIT, E10_EXPIRED, E10_DENY, E10_DUPLICATE, E10_ISOLATION,
    E10_WRONG_SOURCE, E10_EARLY, E10_BAD_PERMIT, E10_CHANNEL_SPLIT
};
enum {
    E10_OK, E10_ARGUMENT, E10_SEQUENCE, E10_AUTHORITY, E10_BOUNDS,
    E10_MISSING, E10_INTEGRITY, E10_DISAGREEMENT, E10_TIME,
    E10_PERMISSION, E10_DUPLICATED, E10_LATCHED
};
typedef struct {
    unsigned next, committed, reason, accepted_mask, votes, isolated, epoch;
    bool initialized, latched;
} E10State;

#ifdef __cplusplus
extern "C" {
#endif
void e10_reset(E10State *s);
bool e10_step(E10State *s, unsigned frame, unsigned votes, unsigned isolated,
              const double input[6], unsigned fault, double output[6]);
#ifdef __cplusplus
}
#endif
#endif
