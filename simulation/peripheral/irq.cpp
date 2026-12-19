/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic IRQ entry supplied by the emulator. No board interfaces. */
#include <stdint.h>

/* The linker script, assembly vectors and host ELF reader use C symbols. */
extern "C" {

#define REG(offset) (*(volatile uint32_t *)(uintptr_t)(0x40000000u + (offset)))
enum {
    TIMER = 0, STARTED = 4, DMA_DEST = 8, DMA_CONTROL = 12, PENDING = 16,
    ACK = 20, PUBLISH = 24, RESULT = 28, UNMASK_AT = 32, CONSUME_AT = 36,
    AT_SERVICE_ONLY = 40
};
enum { FRESH = 1, STALE, TIMEOUT, WRONG_TRANSFER };
enum { AGE_LIMIT = 96, WAIT_LIMIT = 320, REQUEST = 23 };

#if SINK_READBACK
/* One outstanding write. The receiver latches one aligned, atomic report.
 * Zero means pending. A report is a claim, not proof of delivery. */
enum { SINK_REPORT = 44, MAX_READS = 8 };
enum { REPORTED_ACCEPT = 5, REPORTED_REJECT, UNCONFIRMED };

static unsigned read_report(void)
{
    for (unsigned i = 0; i < MAX_READS; ++i) {
        uint32_t word = REG(SINK_REPORT);
        if (word == 0u) continue;
        if (word == ((REQUEST << 16) | 1u)) return REPORTED_ACCEPT;
        if (word == ((REQUEST << 16) | 2u)) return REPORTED_REJECT;
        return UNCONFIRMED;
    }
    return UNCONFIRMED;
}
#endif

struct record { uint32_t stamp, value, request; };
volatile struct record sample __attribute__((aligned(8)));
static volatile struct record mailbox;
static volatile uint32_t ready, serviced;
extern uint32_t bss_begin[], bss_end[];

/* The harness explicitly selects +0x18. Other unexpected vectors stop
 * making progress and fail the instruction budget. */
__attribute__((naked, section(".start"))) void start(void)
{
    __asm__ volatile("b 1f\n"
                     ".rept 5\n b .\n .endr\n"
                     "b irq_entry\n"
                     "b .\n"
                     "1: cpsid if, #0x12\n"
                     "ldr sp, =stack_top - 512\n"
                     "cpsid if, #0x13\n"
                     "ldr sp, =stack_top\n"
                     "b reset_task\n");
}

__attribute__((naked, used)) void irq_entry(void)
{
    __asm__ volatile("push {r0-r3, r12, lr}\n"
                     "bl service\n"
                     "pop {r0-r3, r12, lr}\n"
                     "subs pc, lr, #4\n");
}

__attribute__((used)) void service(void)
{
    if (REG(PENDING)) {
        if (!ready) {
            mailbox.stamp = sample.stamp;
            mailbox.value = sample.value;
            mailbox.request = sample.request;
            serviced = REG(TIMER);
            ready = 1;
        }
        REG(ACK) = 1;
    }
}

static unsigned acquire(void)
{
    uint32_t unmask = REG(UNMASK_AT), consume = REG(CONSUME_AT);
    uint32_t weak = REG(AT_SERVICE_ONLY);
    REG(DMA_DEST) = (uint32_t)(uintptr_t)&sample;
    REG(DMA_CONTROL) = REQUEST;
    uint32_t origin = REG(STARTED);
    uint32_t now, when;
    while (REG(TIMER) - origin < unmask) {
        if (REG(TIMER) - origin >= WAIT_LIMIT) goto timeout;
    }
    __asm__ volatile("cpsie i" ::: "memory");
    while (!ready || REG(TIMER) - origin < consume) {
        if (REG(TIMER) - origin >= WAIT_LIMIT) goto timeout;
    }
    __asm__ volatile("cpsid i" ::: "memory");
    now = REG(TIMER);
    if (now - origin >= WAIT_LIMIT) goto timeout;
    if (mailbox.request != REQUEST) return WRONG_TRANSFER;
    /* Explicit negative control. Delaying consumption can make this
     * service-time-only decision publish an expired record. */
    when = weak ? serviced : now;
    if (when - mailbox.stamp > AGE_LIMIT) return STALE;
    REG(PUBLISH) = mailbox.value;
#if SINK_READBACK
    return read_report();
#else
    return FRESH;
#endif

timeout:
    __asm__ volatile("cpsid i" ::: "memory");
    REG(DMA_CONTROL) = 0;
    return TIMEOUT;
}

__attribute__((noreturn, used)) void reset_task(void)
{
    for (uintptr_t p = (uintptr_t)bss_begin; p < (uintptr_t)bss_end; p += sizeof(uint32_t))
        *(volatile uint32_t *)p = 0;
    REG(RESULT) = acquire();
    for (;;) { /* The harness stops at RESULT. */ }
}

} // extern "C"
