/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic, big-endian test mailbox. The worker's publication decision is
 * deliberately absent. Only the local estimator runs in this ARM image. */
#include "nodes.h"

/* The linker script, assembly vectors and host ELF reader use C symbols. */
extern "C" {

typedef struct {
    unsigned tick, valid, trusted, reset;
    double primary, doppler, down, accel;
} Stimulus;

typedef struct {
    unsigned anchored, clean, age, ready, refusal, recovered;
    double integrated, output, velocity, down, correction, initial_error;
} Report;

Stimulus stimulus;
Report report;
static D13RateBackup state;

static_assert(sizeof(Stimulus) == 48 && offsetof(Stimulus, primary) == 16, "input ABI");
static_assert(sizeof(Report) == 72 && offsetof(Report, integrated) == 24, "output ABI");

__attribute__((section(".start")))
unsigned start(void)
{
    const Stimulus *x = &stimulus;
    if (x->valid > 1u || x->trusted > 1u || x->tick >= M11_FRAMES ||
        x->reset != (x->tick == 0u)) return 0;
    if (x->reset) state = D13RateBackup{};
    D13RateSample sample = {x->tick, x->valid != 0, x->trusted != 0,
                            x->primary, x->doppler, x->down, x->accel};
    d13_rate_backup(&state, sample);
    report = Report{state.anchored, state.clean, state.age, state.ready,
                      state.refusal, state.recovered, state.integrated, state.output,
                      state.velocity, state.down, state.correction, state.initial_error};
    return 1;
}

} // extern "C"
