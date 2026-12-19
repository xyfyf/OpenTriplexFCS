/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The harness sets SP and LR and passes four AAPCS arguments. Only the
 * local receiver survives between calls. Frame zero opens a new session. */
#include "nodes.h"

/* The linker script, assembly vectors and host ELF reader use C symbols. */
extern "C" {

D13Copy inbox[D13_COPIES];
static D13End receiver;
typedef struct {
    D13Decision decision;
    unsigned blocked, holds, generation[3], next;
    double primary, secondary;
} Report;
Report report;
static_assert(sizeof(D13Copy) == 284 && offsetof(D13Copy, wire) == 12, "input ABI");
static_assert(sizeof(Report) == 72 && offsetof(Report, primary) == 56, "output ABI");

__attribute__((section(".start")))
unsigned start(unsigned frame, unsigned count, unsigned index, unsigned options)
{
    if (!frame) {
        if (!d13_open(&receiver, index)) return 0;
        receiver.bridge = options >> 1;
        receiver.limit_step = (options & 1u) != 0;
    }
    if (!d13_decide(&receiver, frame, inbox, count, &report.decision)) return 0;
    report.blocked = receiver.blocked;
    report.holds = receiver.holds;
    for (unsigned i = 0; i < 3; ++i) report.generation[i] = receiver.generation[i];
    report.next = receiver.next;
    report.primary = receiver.primary;
    report.secondary = receiver.secondary;
    return 1;
}

} // extern "C"
