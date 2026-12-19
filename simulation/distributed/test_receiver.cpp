/* SPDX-License-Identifier: GPL-3.0-or-later
 * Local receiver tests. Derive expected commands and ballots from fixed
 * offers without calling the production voter or consulting a peer. */
#include "nodes.h"
#include <assert.h>
#include <stdio.h>

enum { COPIES = N12_LANES * N12_PATHS };
static_assert(D13_REJOIN == 20, "local re-entry requires twenty supported frames");

static M11Offer offer(unsigned lane, double position)
{
    M11Offer p = {.density = 1.225, .speed = 10.};
    p.nav.q[0] = 1.;
    p.nav.p[0] = position;
    /* Equally spaced compatible commands give lane 1 the lowest total
     * distance for a complete trio. A sole pair selects its lower lane. */
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        p.command.thrust[i] = 3700. + 10. * i + lane;
        p.command.tilt[i] = (10. * i + lane + 1.) / 1024.;
    }
    for (unsigned i = 0; i < 4; ++i)
        p.command.surface[i] = -(10. * i + lane + 1.) / 1024.;
    return p;
}

static D13Copy packet(unsigned frame, unsigned lane, unsigned path, uint32_t generation,
                      unsigned release, double position)
{
    M11Offer p = offer(lane, position);
    uint32_t time = frame * N12_PERIOD_US + release;
    N12Origin origin = {generation, frame, time, lane, path};
    D13Copy copy = {.lane = lane, .path = path, .arrival = time + 100u};
    assert(n12_pack(&origin, &p, &copy.wire));
    return copy;
}

static void trio(D13Copy *copies, unsigned frame, uint32_t last_generation)
{
    for (unsigned i = 0; i < N12_LANES; ++i)
        copies[i] = packet(frame, i, 0, i == 2 ? last_generation : 1, N12_RELEASE_US, 0.);
}

static void check_command(const D13End *end, unsigned selected)
{
    F11Actuators command = offer(selected, 0.).command;
    if (end->index < F11_STATIONS) {
        assert(end->primary == command.thrust[end->index]);
        assert(end->secondary == command.tilt[end->index]);
    } else {
        assert(end->primary == command.surface[end->index - F11_STATIONS]);
        assert(end->secondary == 0.);
    }
}

static unsigned enumerate(const D13Copy *pool, D13Copy *queue, unsigned count,
                          unsigned used, unsigned seen)
{
    static const unsigned winners[8] = {M11_NONE, M11_NONE, M11_NONE, 0, M11_NONE, 0, 1, 1};
    unsigned selected = winners[seen];
    for (unsigned node = 0; node < N12_ENDS; ++node) {
        D13End end;
        D13Decision d;
        assert(d13_open(&end, node));
        assert(d13_decide(&end, 0, queue, count, &d));
        assert(d.seen == seen && d.eligible == seen && d.selected == selected);
        assert(d.votes == (selected == M11_NONE ? 0u : seen));
        assert(!d.rejected && !d.late && !d.stale && !d.generation_change);
        assert(end.next == 1 && end.blocked == (7u ^ seen));
        if (selected == M11_NONE) {
            double trim = node < F11_STATIONS ? 2400. * F11_G / static_cast<double>(F11_STATIONS) : 0.;
            assert(end.holds == 1 && end.primary == trim && end.secondary == 0.);
        } else {
            assert(!end.holds);
            check_command(&end, selected);
        }
    }
    unsigned total = 1;
    for (unsigned i = 0; i < COPIES; ++i) {
        if (used & (1u << i)) continue;
        queue[count] = pool[i];
        total += enumerate(pool, queue, count + 1u, used | (1u << i), seen | (1u << pool[i].lane));
    }
    return total;
}

static void order_and_loss(void)
{
    D13Copy pool[COPIES], queue[COPIES];
    for (unsigned i = 0; i < COPIES; ++i)
        pool[i] = packet(0, i / 2u, i % 2u, 1, N12_RELEASE_US, 0.);
    /* Every ordered subset of six simultaneous copies, including empty. */
    assert(enumerate(pool, queue, 0, 0, 0) == 1957u);
}

static void invalid_input(void)
{
    D13End end;
    D13Decision d = {.selected = 99};
    D13Copy copies[D13_COPIES];
    assert(!d13_open(NULL, 0) && !d13_open(&end, N12_ENDS));
    assert(d13_open(&end, 0));
    assert(!d13_decide(NULL, 0, NULL, 0, &d));
    assert(!d13_decide(&end, 0, NULL, 0, NULL));
    assert(!d13_decide(&end, 1, NULL, 0, &d));
    assert(!d13_decide(&end, 0, NULL, 1, &d));
    end.index = N12_ENDS;
    assert(!d13_decide(&end, 0, NULL, 0, &d));
    end.index = 0;
    for (unsigned i = 0; i < D13_COPIES; ++i)
        copies[i] = packet(0, 0, 0, 2, N12_RELEASE_US, 0.);
    assert(!d13_decide(&end, 0, copies, D13_COPIES + 1u, &d));
    copies[1].lane = N12_LANES;
    assert(!d13_decide(&end, 0, copies, 2, &d));
    copies[1] = copies[0];
    copies[1].path = N12_PATHS;
    assert(!d13_decide(&end, 0, copies, 2, &d));
    copies[1] = copies[0];
    copies[1].arrival--;
    assert(!d13_decide(&end, 0, copies, 2, &d));
    assert(!end.next && !end.holds && !end.blocked && end.generation[0] == 1 && d.selected == 99);
    copies[1] = copies[0];
    assert(d13_decide(&end, 0, copies, D13_COPIES, &d));
    assert(d.seen == 1 && !d.votes && d.rejected == D13_COPIES - 1u && end.holds == 1);
    assert(!d13_decide(&end, 0, NULL, 0, &d) && end.next == 1 && end.holds == 1);
    end.next = M11_FRAMES - 1u;
    assert(d13_decide(&end, M11_FRAMES - 1u, NULL, 0, &d));
    assert(!d13_decide(&end, M11_FRAMES, NULL, 0, &d) && end.next == M11_FRAMES);
}

static void arrival_bounds(void)
{
    static const struct { unsigned release; uint32_t arrival; bool valid; } cases[] = {
        {3200, 3199, false}, {3200, 3200, true}, {3200, 3400, true}, {3200, 3401, false},
        {3300, 3499, true}, {3300, 3500, false}, {3499, 3499, true}, {3200, UINT32_MAX, false}
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        D13End end;
        D13Decision d;
        D13Copy copy = packet(0, 1, 1, 2, cases[i].release, 0.);
        copy.arrival = cases[i].arrival;
        assert(d13_open(&end, 0) && d13_decide(&end, 0, &copy, 1, &d));
        assert(d.seen == (cases[i].valid ? 2u : 0u) && d.generation_change == d.seen);
        assert(end.generation[1] == (cases[i].valid ? 2u : 1u));
        assert(d.late == (cases[i].valid ? 0u : 1u) && d.rejected == d.late);
        assert(!d.stale && !d.votes && d.selected == M11_NONE);
    }
}

static void conflict(void)
{
    /* Same-lane copies A0, A1, Bx. A different, valid B invalidates both
     * paths, including when it arrives on an already used path. Sequential
     * reject counts depend on which copy first made the conflict visible. */
    for (unsigned path = 0; path < N12_PATHS; ++path) {
        for (unsigned a = 0; a < 3; ++a) for (unsigned b = 0; b < 3; ++b) {
            if (a == b) continue;
            D13Copy copies[5];
            D13End end;
            D13Decision d;
            trio(copies, 0, 1);
            copies[2 + a] = packet(0, 2, 0, 1, 3200, 0.);
            copies[2 + b] = packet(0, 2, 1, 1, 3200, 0.);
            copies[2 + (3u - a - b)] = packet(0, 2, path, 1, 3200, .01);
            assert(d13_open(&end, 2) && d13_decide(&end, 0, copies, 5, &d));
            assert(d.seen == 3 && d.eligible == 3 && d.votes == 3 && d.selected == 0);
            assert(!d.stale && !d.late && !d.generation_change);
            assert(d.rejected == (a + b == 1u ? 1u : 2u));
            assert(end.blocked == 4 && !end.holds);
            check_command(&end, 0);
        }
    }
}

static void repair_crc(N12Packet *wire)
{
    uint32_t crc = n12_crc32c(wire->b, N12_BYTES - 4);
    for (unsigned i = 0; i < 4; ++i)
        wire->b[N12_BYTES - 4u + i] = (uint8_t)(crc >> (24u - 8u * i));
}

static void generation_and_replay(void)
{
    D13End end;
    D13Decision d;
    D13Copy copies[9];
    assert(d13_open(&end, 9));
    trio(copies, 0, 1);
    copies[3] = packet(0, 2, 1, 2, 3200, 0.);
    copies[3].wire.b[N12_HEADER] ^= 1u; /* bad CRC */
    copies[4] = packet(0, 2, 1, 3, 3200, 0.);
    copies[4].path = 0; /* good CRC, wrong ingress */
    copies[5] = packet(0, 1, 1, 4, 3200, 0.);
    copies[5].lane = 2;
    copies[6] = packet(0, 2, 1, 1, 3200, 0.);
    copies[6].wire.b[11] = 0; /* reserved generation zero, valid CRC */
    repair_crc(&copies[6].wire);
    copies[7] = packet(0, 2, 1, 5, 3200, 0.);
    copies[7].wire.b[N12_HEADER] = 0x7f; /* non-finite position, valid CRC */
    copies[7].wire.b[N12_HEADER + 1] = 0xf0;
    repair_crc(&copies[7].wire);
    copies[8] = packet(1, 2, 1, 6, 3200, 0.); /* future frame */
    assert(d13_decide(&end, 0, copies, 9, &d));
    assert(d.rejected == 6 && d.late == 1 && !d.stale && !d.generation_change);
    assert(d.votes == 7 && d.selected == 1 && end.generation[2] == 1 && !end.blocked);
    check_command(&end, 1);

    D13Copy old = copies[2];
    trio(copies, 1, UINT32_MAX);
    copies[3] = packet(1, 2, 1, UINT32_MAX, 3200, 0.);
    copies[4] = packet(1, 2, 0, 1, 3200, 1.); /* stale generation, current frame */
    copies[5] = old;
    copies[5].arrival = copies[4].arrival; /* previous frame replayed now */
    assert(d13_decide(&end, 1, copies, 6, &d));
    assert(d.seen == 7 && d.eligible == 3 && d.votes == 3 && d.selected == 0);
    assert(d.rejected == 2 && d.late == 1 && d.stale == 1 && d.generation_change == 4);
    assert(end.generation[2] == UINT32_MAX && end.blocked == 4 && end.good[2] == 1);
    assert(end.generation[0] == 1 && end.generation[1] == 1);
    check_command(&end, 0);

    trio(copies, 2, 1); /* the old boot alone cannot count as a recovery frame */
    assert(d13_decide(&end, 2, copies, 3, &d));
    assert(d.seen == 3 && d.votes == 3 && d.stale == 1 && d.rejected == 1);
    assert(!d.generation_change && !end.good[2] && end.generation[2] == UINT32_MAX);
}

static void rejoin(void)
{
    D13End end;
    D13Decision d;
    D13Copy copies[3];
    assert(d13_open(&end, 0));
    trio(copies, 0, 1);
    assert(d13_decide(&end, 0, copies, 2, &d));
    assert(end.blocked == 4 && !end.good[2] && d.votes == 3);
    /* A mismatched observation at the twentieth sample resets progress.
     * A second boot then interrupts another sequence just before re-entry. */
    for (unsigned k = 1; k <= 3u * D13_REJOIN - 1u; ++k) {
        unsigned generation = k < 2u * D13_REJOIN ? 1u : 2u;
        trio(copies, k, generation);
        if (k == D13_REJOIN) copies[2] = packet(k, 2, 0, 1, 3200, 1.);
        assert(d13_decide(&end, k, copies, 3, &d));
        assert(d.seen == 7 && !d.rejected && !end.holds);
        assert(d.generation_change == (k == 2u * D13_REJOIN ? 4u : 0u));
        if (k == 3u * D13_REJOIN - 1u) {
            assert(!end.blocked && !end.good[2] && d.eligible == 7 && d.votes == 7 && d.selected == 1);
        } else {
            unsigned streak = k < 2u * D13_REJOIN ? k % D13_REJOIN : k - 2u * D13_REJOIN + 1u;
            assert(end.blocked == 4 && end.good[2] == streak);
            assert(d.eligible == 3 && d.votes == 3 && d.selected == 0);
        }
    }
}

static void local_hold(void)
{
    D13End isolated, healthy;
    D13Decision d;
    D13Copy copies[3];
    assert(d13_open(&isolated, 1) && d13_open(&healthy, 1));
    for (unsigned k = 0; k <= 2u * D13_REJOIN; ++k) {
        trio(copies, k, 1);
        assert(d13_decide(&healthy, k, copies, 3, &d));
        assert(d.votes == 7 && !healthy.holds && !healthy.blocked);
        /* First latch lane 0's command. Losing lane 1 as well leaves
         * only one anchor. Even a fully agreeing trio cannot self-certify. */
        unsigned count = k == 0 ? 2u : (k == 1 ? 1u : 3u);
        assert(d13_decide(&isolated, k, copies, count, &d));
        check_command(&healthy, 1);
        check_command(&isolated, 0);
        assert(isolated.holds == k);
        if (k) {
            assert(d.seen == (k == 1 ? 1u : 7u) && d.eligible == 1);
            assert(!d.votes && d.selected == M11_NONE && isolated.blocked == 6);
            assert(!isolated.good[1] && !isolated.good[2]);
        }
    }
}

static void incompatible_offers(void)
{
    D13End end;
    D13Decision d;
    D13Copy copies[3];
    assert(d13_open(&end, 4));
    trio(copies, 0, 1);
    assert(d13_decide(&end, 0, copies, 3, &d));
    for (unsigned i = 0; i < 3; ++i) copies[i] = packet(1, i, 0, 1, 3200, (double)i);
    assert(d13_decide(&end, 1, copies, 3, &d));
    assert(d.seen == 7 && !d.votes && d.selected == M11_NONE && end.holds == 1);
    check_command(&end, 1);
    trio(copies, 2, 1);
    copies[1] = packet(2, 1, 0, 1, 3200, 1.);
    assert(d13_decide(&end, 2, copies, 3, &d));
    assert(!end.holds && d.eligible == 7 && d.votes == 5 && d.selected == 0 && end.blocked == 2);
    check_command(&end, 0);
}

static void single_gap(void)
{
    /* All frames before a gap must be complete. A new generation,
     * discontinuity, second omission or rejected copy removes the option. */
    for (unsigned trial = 0; trial < 7u; ++trial) {
        D13End end;
        D13Decision d;
        D13Copy copies[4];
        assert(d13_open(&end, 2));
        end.bridge = trial != 0;
        unsigned prior = trial == 1 ? 19 : 20;
        for (unsigned k = 0; k < prior; ++k) {
            trio(copies, k, 1);
            assert(d13_decide(&end, k, copies, 3, &d) && d.votes == 7);
        }
        trio(copies, prior, 1);
        assert(d13_decide(&end, prior, copies, 1, &d) && !d.votes && end.holds == 1);
        unsigned next = prior + 1;
        trio(copies, next, trial == 2 ? 2u : 1u);
        if (trial == 3) {
            for (unsigned i = 0; i < 3; ++i) copies[i] = packet(next, i, 0, 1, 3200, .36);
        }
        if (trial == 5) copies[3] = copies[0];
        unsigned count = trial == 4 ? 1u : trial == 5 ? 4u : 3u;
        assert(d13_decide(&end, next, copies, count, &d));
        if (trial == 6) {
            assert(d.votes == 7 && !end.holds && !end.blocked && end.full == 1);
            assert(d13_decide(&end, next + 1, NULL, 0, &d) && !end.gap);
        } else assert(!d.votes && end.holds == 2);
    }
}

/* One surviving source, two missing sources and an in-flight copy.
 * Exercise the disposable inbox separately from the actual vote. */
static void two_clean(void)
{
    enum trial {DEFER, NO_TAIL, EMPTY, EARLY, OLD_BOOT, BAD_CRC, TOO_OLD, LATE,
                NOT_MISSING, REPEAT, CONTRADICT, AGAIN, LOST, REBOOT, SHIFT, FAST,
                NO_FRESH, FUTURE, AGE, COUNT};
    for (unsigned trial = 0; trial < COUNT; ++trial) {
        D13End end;
        D13Decision d;
        D13Copy queue[5];
        assert(d13_open(&end, 4));
        end.bridge = D13_TWO_CLEAN;
        unsigned gap = trial == EARLY ? 19u : 20u;
        for (unsigned k = 0; k < gap; ++k) {
            trio(queue, k, 1);
            assert(d13_decide(&end, k, queue, 3, &d) && d.votes == 7);
        }
        trio(queue, gap, 1);
        assert(d13_decide(&end, gap, queue, trial == EMPTY ? 0u : 1u, &d));
        assert(!d.votes && end.holds == 1);
        for (unsigned n = 1; n <= 5; ++n) {
            unsigned k = gap + n, count = 0;
            if ((n == 1 && trial != NO_TAIL && trial != FUTURE) || (n == 2 && trial == AGAIN)) {
                unsigned src = trial == NOT_MISSING ? 0u : 1u;
                unsigned frame = trial == TOO_OLD ? gap - 1u : gap;
                queue[count++] = packet(frame, src, 0, trial == OLD_BOOT ? 2u : 1u, 3200, 0.);
                if (trial == BAD_CRC) queue[0].wire.b[21] ^= 1u;
                if (trial == LATE) queue[0].arrival += 101u;
                if (trial == REPEAT) queue[count++] = queue[0];
                if (trial == CONTRADICT) queue[count++] = packet(gap, src, 1, 1, 3200, .001);
            }
            double x = trial == FAST ? .31 * (n + 1u) : trial == SHIFT && n == 3 ? .36 : .01;
            for (unsigned i = 0; i < N12_LANES; ++i) {
                if (i == 1 && ((n == 1 && trial == NO_FRESH) || (n == 2 && trial == LOST))) continue;
                uint32_t boot = trial == REBOOT && n >= 2 && i == 2 ? 2u : 1u;
                queue[count++] = packet(k, i, 0, boot, 3200, x);
            }
            if (n == 1 && trial == FUTURE) queue[count++] = packet(k + 1u, 1, 0, 1, 3200, 0.);
            if (n == 2 && trial == AGE) {
                queue[count] = packet(k, 2, 1, 1, 3200, x);
                queue[count++].arrival += 101u;
            }
            assert(d13_decide(&end, k, queue, count, &d));
            if (trial == DEFER && n == 1)
                assert(d.late == 1 && d.rejected == 1 && d.seen == 7 && d.eligible == 1);
            if (trial == NO_FRESH && n == 1) assert(d.seen == 5 && d.late == 1);
            if ((trial == DEFER || trial == NO_TAIL) && n >= 3) {
                assert(d.votes == 7 && end.holds == 0 && end.blocked == 0);
                assert(end.full == n - 2u && end.last.nav.p[0] == .01);
            } else {
                assert(!d.votes && end.holds == n + 1u && end.last.nav.p[0] == 0.);
                check_command(&end, 1);
            }
        }
    }
}

static void endpoint_slew(void)
{
    D13End end;
    D13Decision d;
    assert(d13_open(&end, 5));
    end.limit_step = true;
    const double trim = end.primary;
    /* A sender switch makes the winning request drop by 818 N even
     * though neither sender changes by more than 800 N. */
    for (unsigned k = 0; k < 2u; ++k) {
        D13Copy copies[3];
        for (unsigned i = 0; i < 3; ++i) {
            M11Offer x = offer(1, 0.);
            double offset = i == 0 ? 0. : (i == 1 ? -18. : 18.);
            x.command.thrust[5] = trim + offset - (k ? 800. : 0.);
            uint32_t released = k * N12_PERIOD_US + N12_RELEASE_US;
            N12Origin origin = {1, k, released, i, 0};
            copies[i] = D13Copy{.lane = i, .arrival = released + 100u};
            assert(n12_pack(&origin, &x, &copies[i].wire));
        }
        assert(d13_decide(&end, k, copies + k, 3u - k, &d));
        assert(d.votes == (k ? 6u : 7u));
        assert(d.selected == k && end.primary == trim - (double)k*800.);
    }
    /* A missed ballot must not continue toward the prior target. */
    assert(d13_decide(&end, 2, NULL, 0, &d));
    assert(!d.votes && end.primary == trim - 800.);
}

int main(void)
{
    order_and_loss();
    invalid_input();
    arrival_bounds();
    conflict();
    generation_and_replay();
    rejoin();
    local_hold();
    incompatible_offers();
    single_gap();
    two_clean();
    endpoint_slew();
    puts("Local receiver: 1957 ordered subsets x 10 endpoints, timing, replay, conflict, rejoin and hold passed");
    return 0;
}
