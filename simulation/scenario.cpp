/* SPDX-License-Identifier: GPL-3.0-or-later
 * Offline scenario driver. Expected results are kept outside the simulator. */
#include "cases12.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

enum { MAX_EVENTS = 128, EVENT_ARGS = 6 };
typedef enum {
    IMU_DROP, PATH_DROP, RECEIVER_CUT, MONITOR_VETO, STATION_LOSS, EVENT_KIND_COUNT
} EventKind;

typedef struct {
    EventKind kind;
    unsigned start, end, mask, path, receiver;
} Event;

static const char *const kinds[EVENT_KIND_COUNT] = {
    "imu-drop", "path-drop", "receiver-cut", "monitor-veto", "station-loss"
};
static B12Run run;

static bool number(const char *text, unsigned max, unsigned *result)
{
    if (!*text || (*text == '0' && text[1])) return false;
    unsigned value = 0;
    for (; *text; ++text) {
        if (*text < '0' || *text > '9') return false;
        value = value * 10u + (unsigned)(*text - '0');
        if (value > max) return false;
    }
    *result = value;
    return true;
}

static bool read_event(Event *event, char *const args[], unsigned frames)
{
    unsigned kind = 0;
    while (kind < EVENT_KIND_COUNT && strcmp(args[0], kinds[kind])) ++kind;
    if (kind == EVENT_KIND_COUNT) return false;
    event->kind = (EventKind)kind;
    unsigned max_mask = kind == STATION_LOSS ? 63u : 7u;
    return number(args[1], frames - 1u, &event->start) &&
           number(args[2], frames, &event->end) && event->end > event->start &&
           number(args[3], max_mask, &event->mask) && event->mask &&
           number(args[4], N12_PATHS - 1u, &event->path) &&
           number(args[5], N12_ENDS - 1u, &event->receiver) &&
           (kind == PATH_DROP || kind == RECEIVER_CUT || event->path == 0u) &&
           (kind == RECEIVER_CUT || event->receiver == 0u);
}

static void inject(const Event *event, M11Input *input, B12Faults *faults)
{
    if (input->frame < event->start || input->frame >= event->end) return;
    switch (event->kind) {
    case IMU_DROP:
        for (unsigned lane = 0; lane < N12_LANES; ++lane) {
            if (event->mask & (1u << lane)) input->sensor_fault[lane] |= O10_IMU_IO;
        }
        break;
    case PATH_DROP: faults->silence[event->path] |= event->mask; break;
    case RECEIVER_CUT: faults->cut[event->receiver][event->path] |= event->mask; break;
    case MONITOR_VETO: faults->monitor_veto |= event->mask; break;
    case STATION_LOSS: input->world.failed |= event->mask; break;
    case EVENT_KIND_COUNT: break;
    }
}

static void header(void)
{
    printf("frame,committed,commit_count,stage,flight,phase,proposals,permit_a,permit_b,"
           "ready,no_pair,split,accepted,lost,vote,selected");
    const char *const groups[] = {"seen", "votes", "winner"};
    for (unsigned group = 0; group < sizeof(groups) / sizeof(groups[0]); ++group) {
        for (unsigned node = 0; node < N12_ENDS; ++node) printf(",%s%u", groups[group], node);
    }
    putchar('\n');
}

static void row(const B12Run *state)
{
    const B12Report *r = &state->report;
    printf("%u,%u,%" PRIu32 ",%s,%s,%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
           r->frame, r->committed ? 1u : 0u, state->fabric.commits,
           b12_reason(r->cause), m11_code(r->control), m11_phase(r->phase),
           r->proposals, r->permits[0], r->permits[1], r->destinations,
           r->no_pair, r->disagreement, r->accepted, r->lost,
           r->committed ? state->flight.last.votes : 0u,
           r->committed ? state->flight.last.selected : (unsigned)M11_NONE);
    const unsigned *const groups[] = {r->observed, r->voted, r->selected};
    for (unsigned group = 0; group < sizeof(groups) / sizeof(groups[0]); ++group) {
        for (unsigned node = 0; node < N12_ENDS; ++node) printf(",%u", groups[group][node]);
    }
    putchar('\n');
}

static int usage(void)
{
    fputs("triplex_scenario FRAMES [KIND START END MASK PATH RECEIVER ...]\n"
          "Use simulation/run.py with a JSON scenario. Offline simulation only.\n", stderr);
    return 2;
}

int main(int argc, char **argv)
{
    unsigned frames;
    if (argc < 2 || (argc - 2) % EVENT_ARGS || (argc - 2) / EVENT_ARGS > MAX_EVENTS ||
        !number(argv[1], M11_FRAMES, &frames) || !frames) return usage();
    Event events[MAX_EVENTS];
    unsigned count = (unsigned)((argc - 2) / EVENT_ARGS);
    for (unsigned i = 0; i < count; ++i) {
        if (!read_event(&events[i], argv + 2u + i * EVENT_ARGS, frames)) return usage();
    }

    S12Case nominal;
    F11World world;
    f11_defaults(&world);
    if (!s12_lookup("nominal", &nominal) || !b12_init(&run, &world, 91)) return 2;
    header();
    unsigned status = B12_OK;
    for (unsigned k = 0; k < frames && status == B12_OK; ++k) {
        M11Input input;
        B12Faults faults;
        if (!s12_stimulus(&nominal, k, &input, &faults)) return 2;
        for (unsigned i = 0; i < count; ++i) inject(&events[i], &input, &faults);
        status = b12_step(&run, &input, &faults);
        row(&run);
    }
    if (fflush(stdout) || ferror(stdout)) return 4;
    return status == B12_OK ? 0 : 3;
}
