/* SPDX-License-Identifier: GPL-3.0-or-later
 * Experiment-only sampling records. No aircraft bus or actuator format. */
#ifndef LINK11_H
#define LINK11_H
#include <stdbool.h>
#include <stdint.h>

enum {
    L11_SIZE=48, L11_VERSION=1, L11_INPUT=1, L11_PREPARED=2,
    L11_MAX_AGE_NS=2000000, L11_PERIOD_NS=5000000,
    L11_START_NS=250000, L11_PREPARE_NS=3200000, L11_FINISH_NS=3500000
};
enum L11Result {
    L11_OK, L11_ARGUMENT, L11_LENGTH, L11_CRC, L11_TYPE,
    L11_EPOCH, L11_SEQUENCE, L11_TIME, L11_RANGE
};
typedef struct {
    unsigned type, epoch, frame, profile;
    uint64_t timestamp_ns;
    /* INPUT: target N/E/D in mm and yaw in mrad. PREPARED: simulation
     * metadata only. No published record certifies a state commit. */
    int32_t field[4];
} L11Sample;

#ifdef __cplusplus
extern "C" {
#endif
bool l11_encode(const L11Sample *sample, uint8_t wire[L11_SIZE]);
unsigned l11_decode(const uint8_t *wire, unsigned size, unsigned type,
                    unsigned epoch, unsigned frame, unsigned profile,
                    uint64_t now_ns, L11Sample *out);
#ifdef __cplusplus
}
#endif
#endif
