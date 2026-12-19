/* SPDX-License-Identifier: GPL-3.0-or-later
 * Two dissimilar, synthetic pad-relative measurements. Local hover only.
 * The test starts stationary above a flat plane at a surveyed 3 m offset. */
#ifndef PAD11_H
#define PAD11_H
#include <stdint.h>
#include <stdbool.h>
enum { Z11_RANGE=1, Z11_PRESSURE=2, Z11_BYTES=20, Z11_CYCLE=8, Z11_DELAY=3 };
enum { Z11_MONITOR=1, Z11_LOCK=2 };
enum Z11Result {
    Z11_OK, Z11_ORDER, Z11_SOURCE, Z11_INTEGRITY, Z11_GEOMETRY, Z11_PAIR,
    Z11_TRANSIENT, Z11_CONFLICT, Z11_REFERENCE, Z11_BOUNDS, Z11_COVERAGE
};
typedef struct {
    unsigned count;
    uint8_t data[Z11_BYTES];
} Z11Packet;
typedef struct {
    Z11Packet range,pressure;
    bool surveyed;
} Z11Input;
typedef struct {
    unsigned next, pairs, mode, fault, consecutive, first_plus_one;
    double range_m, pressure_m, gap_m, residual_m, origin_sample, predicted_m;
    double position, speed;
    bool valid_range, initialized;
} Z11Observer;
/* Instrument simulator. The two word pairs are slant in mm and vertical
 * cosine in millionths, or pressure in centipascals at the vehicle and pad. */
#ifdef __cplusplus
extern "C" {
#endif
bool z11_pack(unsigned domain,unsigned captured,uint32_t a,uint32_t b,Z11Packet *out);
bool z11_reset(Z11Observer *s,unsigned mode);
unsigned z11_update(Z11Observer *s,unsigned frame,const Z11Input *in,double primary_down);
#ifdef __cplusplus
}
#endif
#endif
