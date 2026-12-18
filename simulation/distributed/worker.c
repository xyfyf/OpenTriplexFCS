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
    return status != D13_INVALID && WRITE(info) && WRITE(measured) &&
           WRITE(allocation) && WRITE(packets);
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

static bool integrate(C12Run *run, uint32_t frame, F11Actuators *previous, unsigned latch_us)
{
    uint32_t mask;
    F11Actuators cmd;
    F11World world;
    f11_defaults(&world);
    if (run->steps != frame || run->status != C12_RUNNING ||
        !take(&mask, sizeof mask) || mask > 63u ||
        !READ(cmd.thrust) || !READ(cmd.tilt) || !READ(cmd.surface)) return false;
    world.failed = mask;
    C12Status status = c12_latched_step(run, &world, previous, &cmd, latch_us, 2);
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
    if (!READ(hello) || (hello[0] >> 16) != 0xD305u) return 2;
    hello[0] &= 0xffffu;
    bool sender = !strcmp(role, "lane");
    bool receiver = !strcmp(role, "end");
    if (sender) {
        if (!d13_start(&lane, hello[0], hello[1], hello[2])) return 2;
    } else if (receiver) {
        if (hello[1] > D13_TWO_CLEAN || hello[2] || !d13_open(&end, hello[0])) return 2;
        end.bridge = hello[1];
    } else {
        F11World world;
        F11Plant start;
        f11_defaults(&world);
        if (strcmp(role, "plant") || !hello[0] || hello[0] > M11_FRAMES || hello[2] ||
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
                  integrate(&motion, frame, &previous, hello[1]);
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
