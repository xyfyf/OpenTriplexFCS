/* SPDX-License-Identifier: GPL-3.0-or-later
 * One-shot checked start for a synthetic partition. Record storage and time
 * inputs belong to the caller. No physical interfaces or persistent drivers. */
#ifndef LAUNCH11_H
#define LAUNCH11_H
#include "epoch11.h"
#include "sil11.h"
#include "mission_port11.h"
#ifdef P11_ENABLE_BENCH12
#include "app12.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum { P11_PROFILE_HOVER=610 };
typedef union {
    S11Trial hover;
    P11Mission tilt;
#ifdef P11_ENABLE_BENCH12
    A12App bench;
#endif
} P11Images;
typedef struct {
    int64_t major_origin_ns;
    int64_t scheduled_release_ns;
    unsigned slot, owner, profile, frames, counter;
    bool warm;
    E11Bank *bank;
    E11Advance advance;
    void *store;
    P11Tap witness;
} P11Launch;
enum P11BootCode {
    P11_BOOT_IDLE, P11_BOOT_ARGUMENT, P11_BOOT_SCHEDULE, P11_BOOT_JOURNAL,
    P11_BOOT_INSTALL, P11_BOOT_STARTED, P11_BOOT_REPEAT, P11_BOOT_BUSY
};
typedef struct {
    unsigned status, reserve, epoch;
    int64_t due_ns;
} P11BootReview;

/* One initialized process image per attempt. A failed installation does not
 * release a reserved epoch. The simulation buffers must outlive the process. */
unsigned p11_launch(const P11Launch *request,P11Images *images);
P11BootReview p11_boot_review(void);

#ifdef __cplusplus
}
#endif
#endif
