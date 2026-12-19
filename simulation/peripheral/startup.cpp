/* SPDX-License-Identifier: GPL-3.0-or-later
 * One freestanding task for an invented MMIO device. No board interfaces. */
#include <stdint.h>

/* The linker script, assembly vectors and host ELF reader use C symbols. */
extern "C" {

#define REG(offset) (*(volatile uint32_t *)(uintptr_t)(0x40000000u + (offset)))
enum {
    TIMER = 0, CAUSE = 4, DMA_DEST = 8, DMA_CONTROL = 12, DMA_STATUS = 16,
    WATCHDOG = 20, PUBLISH = 24, RESULT = 28
};
enum { FRESH = 1, STALE, TIMEOUT, SAFE_RESTART, BAD_STARTUP, TIMER_FAULT };
enum { MAX_AGE = 64, WAIT_LIMIT = 96, WATCHDOG_LIMIT = 256 };

volatile uint32_t sample[2] __attribute__((aligned(8)));
extern uint32_t bss_begin[], bss_end[];

__attribute__((naked, section(".start"))) void start(void)
{
    __asm__ volatile("ldr sp, =stack_top\n"
                     "b reset_task\n");
}

static unsigned acquire(void)
{
    if (sample[0] || sample[1]) return BAD_STARTUP;
    if (REG(CAUSE)) return SAFE_RESTART;
    REG(WATCHDOG) = WATCHDOG_LIMIT;
    REG(DMA_DEST) = (uint32_t)(uintptr_t)sample;
    uint32_t start_time = REG(TIMER);
    REG(DMA_CONTROL) = 1;
    for (;;) {
        uint32_t done = REG(DMA_STATUS);
        uint32_t now = REG(TIMER);
        /* Unsigned differences also cover a wrap during this short wait. */
        if (now - start_time >= WAIT_LIMIT) {
            REG(DMA_CONTROL) = 0;
            return TIMEOUT;
        }
        if (done) {
            if (now == start_time) return TIMER_FAULT;
            if (now - sample[0] > MAX_AGE) return STALE;
            REG(PUBLISH) = sample[1];
            return FRESH;
        }
    }
}

__attribute__((noreturn, used)) void reset_task(void)
{
    for (uintptr_t p = (uintptr_t)bss_begin; p < (uintptr_t)bss_end; p += sizeof(uint32_t))
        *(volatile uint32_t *)p = 0;
    unsigned result = acquire();
    REG(WATCHDOG) = 0;
    REG(RESULT) = result;
    for (;;) { /* The harness stops on RESULT. */ }
}

} // extern "C"
