/* SPDX-License-Identifier: GPL-3.0-or-later
 * In-memory research protocol only. No sockets, hardware I/O, authentication
 * or claims of conformance to an aircraft data bus. */
#ifndef OT_TRANSPORT12_H
#define OT_TRANSPORT12_H

#include "mission11.h"
#include <stddef.h>

enum {
    N12_LANES=3, N12_PATHS=2, N12_ENDS=10,
    N12_HEADER=20, N12_VALUES=31, N12_BODY=8*N12_VALUES, N12_BYTES=N12_HEADER+N12_BODY+4,
    N12_PERIOD_US=5000, N12_RELEASE_US=3200, N12_DEADLINE_US=3500, N12_AGE_US=200
};
enum N12Status {
    N12_OK, N12_ARGUMENT, N12_CRC, N12_FORMAT, N12_SOURCE, N12_EPOCH, N12_FRAME, N12_TIME,
    N12_RANGE, N12_REPEATED, N12_CONFLICT, N12_STATUSES
};
typedef struct {
    uint32_t epoch, frame, release_us;
    unsigned source, path;
} N12Origin;
typedef struct {
    uint32_t epoch, frame;
    unsigned path_seen[2], conflict;
    M11Offer offers[3];
} N12Inbox;
typedef struct { uint8_t b[N12_BYTES]; } N12Packet;

#ifdef __cplusplus
extern "C" {
#endif
uint32_t n12_crc32c(const uint8_t *data, size_t count);
bool n12_pack(const N12Origin *origin, const M11Offer *offer, N12Packet *out);
bool n12_open(N12Inbox *rx, uint32_t epoch, uint32_t frame);
unsigned n12_receive(N12Inbox *rx, unsigned source, unsigned path, uint32_t arrival_us,
                     const uint8_t *packet, size_t length);
bool n12_decide(const N12Inbox *rx, M11Receipt *result);
#ifdef __cplusplus
}
#endif
#endif
