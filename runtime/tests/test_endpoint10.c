#include "endpoint10.h"
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); return 1; \
} } while (0)

static const double original[6] = {0.025, 0.0, -0.0, 10000.0, 4711.11223, 3956.89};
static const double guard[6] = {-6.0, -5.0, -4.0, -3.0, -2.0, -1.0};

static int failures(void)
{
    static const unsigned expected[] = {
        E10_OK, E10_MISSING, E10_INTEGRITY, E10_SEQUENCE, E10_DISAGREEMENT,
        E10_TIME, E10_PERMISSION, E10_DUPLICATED, E10_AUTHORITY,
        E10_AUTHORITY, E10_TIME, E10_INTEGRITY, E10_DISAGREEMENT
    };
    _Static_assert(sizeof expected / sizeof expected[0] == E10_CHANNEL_SPLIT + 1,
                   "one expected diagnostic per fault");
    for (unsigned event = 1U; event <= E10_CHANNEL_SPLIT; ++event) {
        for (unsigned profile = 0; profile < 3U; ++profile) {
            E10State s;
            double out[6], in[6] = {0};
            e10_reset(&s);
            CHECK(e10_step(&s, 0U, 7U, 0U, original, 0U, out));
            if (profile < 2U) memcpy(in, original, sizeof in);
            memcpy(out, guard, sizeof out);
            const unsigned votes = profile == 0U ? 7U : 24U;
            const unsigned isolated = profile == 2U ? 63U : 0U;
            CHECK(!e10_step(&s, 1U, votes, isolated, in, event, out));
            CHECK(s.latched && s.reason == expected[event] && s.accepted_mask == 0U);
            CHECK(s.committed == 1U && s.next == 1U && s.votes == 7U && s.epoch == 1U);
            CHECK(!memcmp(out, guard, sizeof out));
            CHECK(!e10_step(&s, 1U, 7U, 0U, original, 0U, out));
            CHECK(s.reason == expected[event] && !memcmp(out, guard, sizeof out));
        }
    }
    return 0;
}

int main(void)
{
    E10State s = {0};
    double out[6], in[6];
    memcpy(out, guard, sizeof out);
    CHECK(!e10_step(NULL, 0U, 7U, 0U, original, 0U, out));
    CHECK(!e10_step(&s, 0U, 7U, 0U, original, 0U, out));
    CHECK(!memcmp(out, guard, sizeof out));
    e10_reset(&s);
    CHECK(!e10_step(&s, 0U, 7U, 0U, NULL, 0U, out));
    e10_reset(&s);
    CHECK(!e10_step(&s, 0U, 7U, 0U, original, 0U, NULL));
    e10_reset(&s);
    CHECK(!e10_step(&s, 0U, 7U, 0U, original, 99U, out));
    e10_reset(&s);
    CHECK(!e10_step(&s, 0U, 7U, 64U, original, 0U, out));
    CHECK(!memcmp(out, guard, sizeof out));

    unsigned accepted = 0;
    for (unsigned votes = 0; votes < 64U; ++votes) {
        const unsigned primary_count = (votes & 1U) + ((votes >> 1U) & 1U) + ((votes >> 2U) & 1U);
        const bool valid = (votes < 8U && primary_count >= 2U) || votes == 24U;
        for (unsigned mask = 0; mask < 64U; ++mask) {
            for (unsigned k = 0; k < 6U; ++k) in[k] = (mask & (1U << k)) ? 0.0 : original[k];
            e10_reset(&s);
            memcpy(out, guard, sizeof out);
            CHECK(e10_step(&s, 0U, votes, mask, in, 0U, out) == valid);
            if (valid) {
                ++accepted;
                CHECK(!memcmp(in, out, sizeof in) && s.accepted_mask == 63U && s.epoch == 1U);
            } else {
                CHECK(!memcmp(guard, out, sizeof out) && s.reason == E10_AUTHORITY);
            }
        }
    }
    CHECK(accepted == 320U);
    const double bad[] = {-0.001, 10000.001, NAN, INFINITY, -INFINITY};
    for (unsigned k = 0; k < 6U; ++k) {
        for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
            memcpy(in, original, sizeof in);
            in[k] = bad[i];
            e10_reset(&s);
            memcpy(out, guard, sizeof out);
            CHECK(!e10_step(&s, 0U, 7U, 0U, in, 0U, out));
            CHECK(!memcmp(guard, out, sizeof out) && s.reason == E10_BOUNDS);
        }
        in[k] = 0.001;
        e10_reset(&s);
        CHECK(!e10_step(&s, 0U, 7U, 1U << k, in, 0U, out));
        CHECK(s.reason == E10_BOUNDS && !memcmp(guard, out, sizeof out));
    }
    CHECK(failures() == 0);
    e10_reset(&s);
    CHECK(e10_step(&s, 0U, 3U, 0U, original, 0U, out) && s.epoch == 1U);
    CHECK(e10_step(&s, 1U, 3U, 0U, original, 0U, out) && s.epoch == 1U);
    CHECK(e10_step(&s, 2U, 24U, 0U, original, 0U, out) && s.epoch == 2U);
    CHECK(e10_step(&s, 3U, 24U, 2U, original, 0U, out) && s.epoch == 3U);
    CHECK(!e10_step(&s, 3U, 24U, 2U, original, 0U, out) && s.reason == E10_SEQUENCE);
    e10_reset(&s);
    CHECK(!e10_step(&s, 1U, 7U, 0U, original, 0U, out) && s.reason == E10_SEQUENCE);
    e10_reset(&s);
    s.next = UINT_MAX;
    CHECK(!e10_step(&s, UINT_MAX, 7U, 0U, original, 0U, out));
    e10_reset(&s);
    s.epoch = UINT_MAX;
    CHECK(!e10_step(&s, 0U, 7U, 0U, original, 0U, out));
    e10_reset(&s);
    for (unsigned frame = 0; frame < 400U; ++frame) {
        memcpy(in, original, sizeof in);
        in[1] = 0.333333333333333 * (double)frame;
        CHECK(e10_step(&s, frame, 7U, 0U, in, E10_NORMAL, out));
        CHECK(!memcmp(in, out, sizeof in));
    }
    CHECK(s.committed == 400U && s.next == 400U && !s.latched);
    puts("PASS endpoint10 4096 mask pairs, 36 injected transactions, 400-frame bitwise replay");
    return 0;
}
