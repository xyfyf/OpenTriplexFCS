/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "guards10.h"
#include <limits.h>
#include <math.h>
#include <stdio.h>

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); return 1; \
} } while (0)

static int zones(void)
{
    G10State s;
    for (unsigned zone = 0U; zone < 4U; ++zone) {
        G10Input in = { .power_kw = {900., 900., 900., 900.} };
        g10_reset(&s);
        for (unsigned frame = 0U; frame < 500U; ++frame)
            CHECK(g10_step(&s, frame, &in) == G10_OK);
        CHECK(s.peak_frames[zone] == 0U);
        in.power_kw[zone] = 1000.;
        for (unsigned frame = 500U; frame < 900U; ++frame)
            CHECK(g10_step(&s, frame, &in) == G10_OK);
        CHECK(s.peak_frames[zone] == 400U && s.next == 900U);
        for (unsigned j = 0U; j < 4U; ++j)
            if (j != zone) CHECK(s.peak_frames[j] == 0U);
        in.power_kw[zone] = nextafter(900., 1000.);
        CHECK(g10_step(&s, 900U, &in) == G10_PEAK);
        CHECK(s.next == 900U && s.latched && s.bad_index == zone);
        in.power_kw[zone] = 0.;
        CHECK(g10_step(&s, 900U, &in) == G10_PEAK);
        CHECK(s.peak_frames[zone] == 400U);
        g10_reset(&s);
        CHECK(g10_step(&s, 0U, &in) == G10_OK);
        CHECK(s.peak_frames[zone] == 0U && !s.latched);
        const double invalid[] = {-0.001, nextafter(1000., 1001.), NAN, INFINITY, -INFINITY};
        for (unsigned i = 0U; i < sizeof invalid / sizeof invalid[0]; ++i) {
            g10_reset(&s);
            in.power_kw[zone] = invalid[i];
            CHECK(g10_step(&s, 0U, &in) == G10_POWER);
            CHECK(s.bad_index == zone && s.next == 0U);
        }
    }
    /* Four full peak budgets, then cool only one of the four zones. */
    G10Input in = { .power_kw = {950., 950., 950., 950.} };
    g10_reset(&s);
    for (unsigned i = 0U; i < 400U; ++i) CHECK(g10_step(&s, i, &in) == G10_OK);
    for (unsigned j = 0U; j < 4U; ++j) in.power_kw[j] = 900.;
    in.power_kw[0] = 800.;
    for (unsigned i = 0U; i < 3U; ++i) CHECK(g10_step(&s, s.next, &in) == G10_OK);
    CHECK(s.peak_frames[0] == 400U && s.cool_frames[0] == 3U);
    in.power_kw[0] = nextafter(800., 900.);
    CHECK(g10_step(&s, s.next, &in) == G10_OK);
    CHECK(s.peak_frames[0] == 400U && s.cool_frames[0] == 0U);
    in.power_kw[0] = 800.;
    for (unsigned i = 0U; i < 4U; ++i) CHECK(g10_step(&s, s.next, &in) == G10_OK);
    CHECK(s.peak_frames[0] == 399U && s.peak_frames[1] == 400U);
    in.power_kw[0] = 950.;
    CHECK(g10_step(&s, s.next, &in) == G10_OK && s.peak_frames[0] == 400U);
    in.power_kw[0] = 700.;
    for (unsigned i = 0U; i < 1599U; ++i) CHECK(g10_step(&s, s.next, &in) == G10_OK);
    CHECK(s.peak_frames[0] == 1U && s.cool_frames[0] == 3U);
    CHECK(g10_step(&s, s.next, &in) == G10_OK && s.peak_frames[0] == 0U);
    CHECK(s.peak_frames[3] == 400U);
    /* An earlier zone would spend a credit. A later rejection must undo it. */
    in.power_kw[0] = 1000.;
    in.power_kw[3] = 1000.;
    CHECK(g10_step(&s, s.next, &in) == G10_PEAK);
    CHECK(s.bad_index == 3U && s.peak_frames[0] == 0U);
    return 0;
}

static int angles(void)
{
    G10State s;
    for (unsigned axis = 0U; axis < 6U; ++axis) {
        const unsigned other = (axis + 3U) % 6U;
        G10Input in = {0};
        g10_reset(&s);
        in.tilt_command[axis] = in.tilt_command[other] = 0.5;
        CHECK(g10_step(&s, 0U, &in) == G10_OK);
        in.tilt[axis] = -0.002;
        CHECK(g10_step(&s, 1U, &in) == G10_OK);
        in.tilt[axis] = nextafter(-0.002, -1.);
        CHECK(g10_step(&s, 2U, &in) == G10_REVERSE && s.bad_index == axis);

        g10_reset(&s);
        in.tilt_command[axis] = in.tilt_command[other] = 0.;
        in.tilt[axis] = in.tilt[other] = 0.5;
        CHECK(g10_step(&s, 0U, &in) == G10_OK);
        in.tilt[axis] = 0.501;
        CHECK(g10_step(&s, 1U, &in) == G10_OK);
        in.tilt[axis] = 0.5019;
        CHECK(g10_step(&s, 2U, &in) == G10_OK);
        in.tilt[axis] = 0.5021;
        CHECK(g10_step(&s, 3U, &in) == G10_REVERSE);
        CHECK(s.bad_index == axis && s.next == 3U && s.previous[axis] == 0.5019);

        g10_reset(&s);
        in = (G10Input){0};
        in.tilt[axis] = 0.04;
        CHECK(g10_step(&s, 0U, &in) == G10_OK);
        in.tilt[axis] = nextafter(0.04, 1.);
        CHECK(g10_step(&s, 1U, &in) == G10_DIFFERENTIAL && s.bad_index == axis % 3U);
        g10_reset(&s);
        in.tilt[axis] = 0.;
        in.tilt_command[axis] = 0.04;
        CHECK(g10_step(&s, 0U, &in) == G10_OK);
        in.tilt_command[axis] = nextafter(0.04, 1.);
        CHECK(g10_step(&s, 1U, &in) == G10_DIFFERENTIAL);

        const double invalid[] = {NAN, INFINITY, -INFINITY, -0.021, 1.60};
        for (unsigned k = 0U; k < sizeof invalid / sizeof invalid[0]; ++k) {
            in = (G10Input){0};
            g10_reset(&s);
            in.tilt[axis] = invalid[k];
            CHECK(g10_step(&s, 0U, &in) == G10_TRAVEL);
            g10_reset(&s);
            in.tilt[axis] = 0.;
            in.tilt_command[axis] = invalid[k];
            CHECK(g10_step(&s, 0U, &in) == G10_TRAVEL);
        }
    }
    /* Deliberate reversal of both commands resets progress in the new direction. */
    G10Input in = {0};
    g10_reset(&s);
    CHECK(g10_step(&s, 0U, &in) == G10_OK);
    in.tilt_command[0] = in.tilt_command[3] = 0.6;
    in.tilt[0] = in.tilt[3] = 0.04;
    CHECK(g10_step(&s, 1U, &in) == G10_OK);
    in.tilt_command[0] = in.tilt_command[3] = 0.;
    in.tilt[0] = in.tilt[3] = 0.02;
    CHECK(g10_step(&s, 2U, &in) == G10_OK);
    return 0;
}

static int squat_switches(void)
{
    G10State s;
    for (unsigned mask = 0U; mask < 8U; ++mask) {
        for (unsigned idle = 0U; idle < 2U; ++idle) {
            const bool eligible = idle != 0U && (mask == 3U || mask >= 5U);
            G10Input in = { .ground_mask = mask, .pilot_idle = idle != 0U };
            g10_reset(&s);
            for (unsigned i = 0U; i < 200U; ++i) {
                CHECK(g10_step(&s, i, &in) == G10_OK);
                CHECK(s.ground_confirmed == (eligible && i >= 99U));
            }
            CHECK(s.ground_frames == (eligible ? 100U : 0U));
            in.pilot_idle = false;
            CHECK(g10_step(&s, 200U, &in) == G10_OK && !s.ground_confirmed);
        }
    }
    G10Input in = { .ground_mask = 7U, .pilot_idle = true };
    g10_reset(&s);
    for (unsigned i = 0U; i < 99U; ++i) CHECK(g10_step(&s, i, &in) == G10_OK);
    in.ground_mask = 1U;
    CHECK(g10_step(&s, 99U, &in) == G10_OK && s.ground_frames == 0U);
    in.ground_mask = 3U;
    for (unsigned i = 0U; i < 100U; ++i) CHECK(g10_step(&s, s.next, &in) == G10_OK);
    CHECK(s.ground_confirmed);
    in.ground_mask = 8U;
    CHECK(g10_step(&s, s.next, &in) == G10_GROUND_INPUT);
    CHECK(!s.ground_confirmed && s.latched);
    return 0;
}

int main(void)
{
    G10Input in = {0};
    G10State s = {0};
    CHECK(g10_step(NULL, 0U, &in) == G10_ARGUMENT);
    CHECK(g10_step(&s, 0U, &in) == G10_ARGUMENT);
    g10_reset(&s);
    CHECK(g10_step(&s, 0U, NULL) == G10_ARGUMENT);
    g10_reset(&s);
    CHECK(g10_step(&s, 1U, &in) == G10_SEQUENCE);
    CHECK(g10_step(&s, 0U, &in) == G10_SEQUENCE);
    g10_reset(&s);
    CHECK(g10_step(&s, 0U, &in) == G10_OK);
    CHECK(g10_step(&s, 0U, &in) == G10_SEQUENCE);
    g10_reset(&s);
    s.next = UINT_MAX;
    CHECK(g10_step(&s, UINT_MAX, &in) == G10_SEQUENCE);
    CHECK(zones() == 0);
    CHECK(angles() == 0);
    CHECK(squat_switches() == 0);
    puts("PASS guards10 four power zones, six tilt axes, sixteen ground/idle combinations");
    return 0;
}
