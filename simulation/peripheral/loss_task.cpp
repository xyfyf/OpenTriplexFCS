/* SPDX-License-Identifier: GPL-3.0-or-later
 * Big-endian test ABI. The host supplies already measured inputs, proposed
 * thrust and the publication outcome. Only this lane's descent state persists. */
#include "nodes.h"

/* The linker script, assembly vectors and host ELF reader use C symbols. */
extern "C" {

enum { REJECTED, PUBLISHED, NO_TRIAL };
enum { SAMPLE, WINDOWED, INTEGRATED, SUSTAINED, COMPENSATED };
enum { RESET = 1, COAST = 2 };

typedef struct {
    unsigned boot, outcome, confirm, mode, fresh, paired, valid, inertial;
    double accel, down, velocity, nav_down, nav_velocity, rate, speed, q[4];
    double thrust[6], tilt[6], sent[6];
} Stimulus;

typedef struct {
    D13Evidence evidence;
    unsigned samples, count, cursor, valid, age, used;
    double down, velocity, published[F11_STATIONS], older0, older3, totals[D13_EXTRA+1];
} Report;

Stimulus stimulus;
Report report;
static D13Descent state;

static_assert(sizeof(Stimulus) == 264 && offsetof(Stimulus, accel) == 32, "input ABI");
static_assert(sizeof(Report) == 216 && offsetof(Report, down) == 80 &&
               offsetof(Report, totals) == 160, "output ABI");

__attribute__((section(".start")))
unsigned start(void)
{
    const Stimulus *x = &stimulus;
    if (x->outcome > NO_TRIAL || x->mode > COMPENSATED ||
        (x->confirm != D13_CONFIRM && x->confirm != D13_EXTRA) ||
        (x->mode >= INTEGRATED && x->confirm != D13_EXTRA) ||
        (x->boot && x->boot != RESET && x->boot != (RESET | COAST))) return 0;
    if (x->boot) {
        state = D13Descent{.confirm = x->confirm, .windowed = x->mode == WINDOWED};
        state.integral.enabled = x->mode >= INTEGRATED;
        state.integral.sustained = x->mode >= SUSTAINED;
        state.integral.compensated = x->mode == COMPENSATED;
        state.coast.enabled = (x->boot & COAST) != 0;
    }
    V11Pair pair = {.local_down_m = {.value = x->down, .valid = (x->valid & 1u) != 0},
                    .doppler_down_mps = {.value = x->velocity, .valid = (x->valid & 2u) != 0}};
    if (state.coast.enabled) d13_coast(&state.coast, x->fresh, x->paired, &pair, x->accel);

    /* As in d13_tick, the auxiliary estimate advances before the proposal.
     * A failed release discards the trial and interrupts the committed state. */
    D13Descent trial = state;
    F11Sense sense = {.speed = x->speed, .mass = 2400.};
    sense.nav.p[2] = x->nav_down;
    sense.nav.v[2] = x->nav_velocity;
    sense.nav.omega[0] = x->rate;
    for (unsigned i = 0; i < 4; ++i) sense.nav.q[i] = x->q[i];
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        sense.feedback.thrust[i] = x->thrust[i];
        sense.feedback.tilt[i] = x->tilt[i];
    }
    if (x->outcome != NO_TRIAL)
        d13_observe_loss(&trial, D13_ENDPOINT, &sense, x->inertial, x->accel);
    if (x->outcome == PUBLISHED) {
        /* The current proposal becomes history only after observation.
         * The detector cannot consult the current receiver or actuator. */
        F11Action action = {};
        for (unsigned i = 0; i < F11_STATIONS; ++i) action.command.thrust[i] = x->sent[i];
        d13_published(&trial, &action);
        state = trial;
    } else d13_interrupted(&state);

    const D13Integral *h = &state.integral;
    report = Report{state.evidence, state.samples, h->count, h->cursor,
                      state.coast.valid, state.coast.age, state.coast.used,
                      state.coast.down, state.coast.velocity, {0}, state.older[0], state.older[1], {0}};
    for (unsigned i = 0; i < F11_STATIONS; ++i) report.published[i] = state.published[i];
    /* Only committed points are visible. A cleared window exposes no stale
     * slot even though the production ring still contains its old bytes. */
    for (unsigned i = 0; i < h->count; ++i) {
        unsigned slot = (h->cursor + D13_EXTRA + 2u - h->count + i) % (D13_EXTRA + 2u);
        report.totals[i] = h->points[slot].total;
    }
    return 1;
}

} // extern "C"
