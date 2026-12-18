/* SPDX-License-Identifier: GPL-3.0-or-later
 * Local child process protocol. Native-endian uint32_t and binary64 arrays,
 * no pointers, padding, file access, wall-clock time or network connection.
 * Between virtual senders and receivers the payload is always OT12. */
#include "nodes.h"
#include "motion12.h"
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

static bool take(void *data, size_t size)
{
    return fread(data, 1, size, stdin) == size;
}

static bool put(const void *data, size_t size)
{
    return fwrite(data, 1, size, stdout) == size;
}

#define READ(field) take((field), sizeof(field))
#define WRITE(field) put((field), sizeof(field))

static bool sense_input(D13Sample *sample)
{
    O10Truth *x = &sample->stimulus.body;
    F11Actuators *a = &sample->stimulus.actual;
    return READ(x->p) && READ(x->v) && READ(x->q) && READ(x->omega) &&
           READ(x->specific_force) && READ(a->thrust) && READ(a->tilt) && READ(a->surface) &&
           take(&sample->pressure_pa, sizeof(double));
}

static bool lane_tick(D13Lane *lane, uint32_t frame)
{
    uint32_t flags;
    D13Sample sample = {.frame = frame};
    if (!take(&flags, sizeof flags) || !take(&sample.down_bias_m, sizeof(double)) ||
        !take(&sample.down_rate_bias_mps, sizeof(double)) ||
        !take(&sample.tracker_bias_m, sizeof(double)) ||
        !take(&sample.doppler_bias_mps, sizeof(double)) ||
        !sense_input(&sample)) return false;
    sample.flags = flags;
    N12Packet packets[2] = {0};
    uint32_t status = d13_tick(lane, &sample, packets);
    /* Observer-only telemetry. It does not travel on OT12 or enter a ballot. */
    uint32_t info[] = {status, lane->height_source, status == D13_SENT ? lane->limited : 0u,
                       lane->quality};
    double measured[] = {lane->primary_down, lane->devices.nav.p[2], lane->devices.nav.v[2],
                         lane->accel};
    double allocation[8] = {0};
    if (status == D13_SENT) {
        for (unsigned j = 0; j < 4; ++j) {
            allocation[j] = lane->law.last[j];
            allocation[4+j] = lane->law.residual[j];
        }
    }
    if (status == D13_INVALID || !WRITE(info) || !WRITE(measured) ||
        !WRITE(allocation) || !WRITE(packets)) return false;
    if (!lane->policy) return true;
    D13Evidence e = status == D13_SENT ? lane->descent.evidence : (D13Evidence){0};
    uint32_t diagnosis[] = {e.candidate, e.count, e.active, e.accel_valid};
    double signals[] = {e.accel, e.error, e.predicted, e.observed, e.reference};
    if (!WRITE(diagnosis) || !WRITE(signals)) return false;
    if (!lane->descent.coast.enabled) return true;
    D13Coast *c = &lane->descent.coast;
    uint32_t status_words[] = {c->valid, c->age, c->used};
    double position[] = {c->down, c->velocity};
    if (!WRITE(status_words) || !WRITE(position)) return false;
    if (!c->control) return true;
    uint32_t adjusted = status == D13_SENT && c->adjusted;
    double local = adjusted ? c->local_down : 0.;
    if (!put(&adjusted, sizeof adjusted) || !put(&local, sizeof local)) return false;
    if (!lane->rate_enabled) return true;
    const D13RateBackup *r = &lane->backup;
    uint32_t applied = status == D13_SENT && e.active && lane->descent.use_rate;
    uint32_t rate_flags[] = {r->anchored, r->clean, r->age, r->ready, applied,
                             r->refusal, r->recovered};
    double rates[] = {r->integrated, r->output};
    return WRITE(rate_flags) && WRITE(rates);
}

static bool decide(D13End *end, uint32_t frame)
{
    uint32_t count;
    if (!take(&count, sizeof count) || count > D13_COPIES) return false;
    D13Copy items[D13_COPIES];
    for (unsigned i = 0; i < count; ++i) {
        uint32_t prefix[3];
        if (!READ(prefix) || !READ(items[i].wire.b)) return false;
        items[i].lane = prefix[0];
        items[i].path = prefix[1];
        items[i].arrival = prefix[2];
    }
    D13Decision d;
    if (!d13_decide(end, frame, items, count, &d)) return false;
    uint32_t info[] = {d.seen, d.eligible, d.votes, d.selected, d.rejected, d.stale, d.late,
                       d.generation_change, end->blocked, end->holds,
                       end->generation[0], end->generation[1], end->generation[2]};
    double output[] = {end->primary, end->secondary};
    return WRITE(info) && WRITE(output);
}

static bool state(const C12Run *run)
{
    const O10Truth *x = &run->plant.body;
    const F11Actuators *a = &run->plant.actual;
    uint32_t info[] = {run->steps, run->status, run->limit_mask};
    double summary[] = {run->pressure, run->roll, run->pitch, run->yaw};
    return WRITE(info) && WRITE(x->p) && WRITE(x->v) && WRITE(x->q) && WRITE(x->omega) &&
           WRITE(x->specific_force) && WRITE(a->thrust) && WRITE(a->tilt) && WRITE(a->surface) &&
           WRITE(summary);
}

static bool integrate(C12Run *run, uint32_t frame, F11Actuators *previous,
                      unsigned latch_us, unsigned thrust_tau_ms)
{
    uint32_t mask, caps[F11_STATIONS];
    F11Actuators cmd;
    F11World world;
    f11_defaults(&world);
    if (run->steps != frame || run->status != C12_RUNNING ||
        !take(&mask, sizeof mask) || mask > 63u || !READ(caps) ||
        !READ(cmd.thrust) || !READ(cmd.tilt) || !READ(cmd.surface) || !f11_bounds(&cmd)) return false;
    /* The physical ceiling changes at the frame boundary, even with a
     * delayed latch. Keep the original request for the following frame. */
    F11Actuators old = *previous, next = cmd;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        if (!caps[j] || caps[j] > 7000u || (caps[j] < 7000u && (mask & (1u << j)))) return false;
        if (old.thrust[j] > caps[j]) old.thrust[j] = caps[j];
        if (next.thrust[j] > caps[j]) next.thrust[j] = caps[j];
    }
    world.failed = mask;
    if (thrust_tau_ms) world.thrust_tau = (double)thrust_tau_ms/1000.;
    C12Status status = c12_latched_step(run, &world, &old, &next, latch_us, 2);
    if (status == C12_INVALID) return false;
    if (status != C12_NUMERIC) *previous = cmd;
    return state(run);
}

static int worker(const char *role)
{
    uint32_t hello[3];
    D13Lane lane;
    D13End end;
    C12Run motion;
    F11Actuators previous;
    /* Couple both ends of this local pipe to the same record layout.
     * Keep the hello length fixed. A stale worker must fail before either
     * end can block waiting for a longer binary reply. */
    if (!READ(hello) || (hello[0] >> 16) != 0xD307u) return 2;
    hello[0] &= 0xffffu;
    bool sender = !strcmp(role, "lane");
    bool receiver = !strcmp(role, "end");
    if (sender) {
        unsigned options = hello[0] >> 8;
        unsigned policy = options & 7u;
        static const unsigned noise[] = {0, 5, 25, 50};
        bool persistent = (options & 8u) != 0;
        bool coast = (options & 16u) != 0;
        bool windowed = (options & 128u) != 0;
        bool integral = (hello[0] & 128u) != 0;
        bool control = (hello[0] & 64u) != 0;
        bool sustained = (hello[0] & 32u) != 0;
        bool backup = (hello[0] & 16u) != 0;
        bool compensate = (hello[0] & 8u) != 0;
        if (policy > D13_ENDPOINT || ((persistent || windowed) && !policy) ||
            (coast && policy < D13_DIRECT) ||
            (integral && (windowed || !persistent)) ||
            (control && !coast) ||
            (sustained && !integral) ||
            (compensate && !sustained) ||
            (backup && !control) ||
            !d13_start(&lane, hello[0] & 7u, hello[1], hello[2]))
            return 2;
        lane.policy = policy;
        lane.noise_n = noise[(options >> 5) & 3u];
        lane.descent.confirm = persistent ? D13_EXTRA : D13_CONFIRM;
        lane.descent.coast.enabled = coast;
        lane.descent.coast.control = control;
        lane.descent.windowed = windowed;
        lane.descent.integral.enabled = integral;
        lane.descent.integral.sustained = sustained;
        lane.descent.integral.compensated = compensate;
        lane.rate_enabled = backup;
    } else if (receiver) {
        if (hello[1] > D13_TWO_CLEAN || hello[2] > 1 || !d13_open(&end, hello[0])) return 2;
        end.bridge = hello[1];
        end.limit_step = hello[2] == 1;
    } else {
        F11World world;
        F11Plant start;
        f11_defaults(&world);
        if (hello[2]) world.thrust_tau = (double)hello[2]/1000.;
        if (strcmp(role, "plant") || !hello[0] || hello[0] > M11_FRAMES ||
            (hello[2] && (hello[2] < 45 || hello[2] > 250)) ||
            (hello[1] && (hello[1] < N12_RELEASE_US || hello[1] >= N12_PERIOD_US)) ||
            !f11_reset(&start, &world) || !c12_init(&motion, &start, &world, C12_GROUND_DOWN_M, hello[0]) ||
            !state(&motion) || fflush(stdout)) return 2;
        previous = start.actual; /* The first interval has only the initial trim in memory. */
    }
    for (;;) {
        uint32_t frame;
        size_t n = fread(&frame, 1, sizeof frame, stdin);
        if (!n && feof(stdin) && !ferror(stdin)) return 0;
        if (n != sizeof frame || frame >= M11_FRAMES) return 2;
        bool ok = sender ? lane_tick(&lane, frame) : receiver ? decide(&end, frame) :
                  integrate(&motion, frame, &previous, hello[1], hello[2]);
        if (!ok || fflush(stdout)) return 2;
    }
}

int main(int argc, char **argv)
{
#ifdef _WIN32
    if (_setmode(_fileno(stdin), _O_BINARY) == -1 ||
        _setmode(_fileno(stdout), _O_BINARY) == -1) return 2;
#endif
    if (argc != 2) {
        fputs("Local SIL worker. Use simulation/distributed/run.py.\n", stderr);
        return 2;
    }
    return worker(argv[1]);
}
