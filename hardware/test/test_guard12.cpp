/* SPDX-License-Identifier: GPL-3.0-or-later
 * Run alone for contract tests or with --vectors for timed Verilog comparison.
 * Directed expectations do not use guard12.h timing constants. */
#include "guard12.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

constexpr unsigned SUPPLY = G12_RESET_N | G12_POWER | G12_WD | G12_MON;
constexpr unsigned CLOCKS = G12_CLOCK | G12_WCLOCK;
constexpr unsigned REQS = G12_REQ_A | G12_REQ_B | G12_TX;
constexpr unsigned ENABLED = SUPPLY | REQS | CLOCKS;
constexpr unsigned GRANTS = G12_A | G12_B | G12_GATE | G12_QUAL;
constexpr unsigned ALL_OK = GRANTS | G12_WINDOW | G12_FRAME;
static bool vectors;
static unsigned observations;
static G12State model;

static unsigned sample(unsigned pins)
{
    unsigned out = g12_drive(&model,pins);
    if (vectors) printf("%03x %02x\n",pins,out);
    ++observations;
    if (out & GRANTS) {
        assert((out & (G12_FRAME|G12_WINDOW|G12_QUAL)) == (G12_FRAME|G12_WINDOW|G12_QUAL));
        assert((out & (G12_FAULT|G12_WFAULT)) == 0);
        assert((pins & (SUPPLY|G12_ARM)) == SUPPLY);
        assert(!!(out & G12_A) == !!(pins & G12_REQ_A));
        assert(!!(out & G12_B) == !!(pins & G12_REQ_B));
        assert(!!(out & G12_GATE) == !!(pins & G12_TX));
    }
    return out;
}

static void start(void)
{
    assert(!sample(0));
    assert(!sample(ENABLED));
    assert(!sample(ENABLED|G12_ARM));
    assert(model.fast.mode == G12_RUNNING && model.independent.mode == G12_RUNNING);
}

static void sweep(void)
{
    for (unsigned first = 0; first <= 50; ++first) {
        start();
        bool valid = first >= 2 && first <= 31;
        for (unsigned k = 0; k < 150; ++k) {
            unsigned toggle = ((k/50u + (k%50u >= first ? 1u:0u)) & 1u) ? static_cast<unsigned>(G12_DONE) : 0u;
            unsigned out = sample(ENABLED | toggle);
            bool expected = valid && k%50u >= 32 && k%50u <= 34;
            assert((out & GRANTS) == (expected ? GRANTS : 0u));
            if (!valid && k>=31) assert(out & G12_FAULT);
        }
    }
    for (unsigned first = 2; first <= 31; ++first) {
        for (unsigned second = first + 1; second < 50; ++second) {
            start();
            for (unsigned k = 0; k < 70; ++k) {
                unsigned out = sample(ENABLED | ((k>=first && k<second) ? static_cast<unsigned>(G12_DONE) : 0u));
                if (k>=second) assert((out & (GRANTS|G12_FAULT)) == G12_FAULT);
            }
        }
    }
}

static void open_slice(void)
{
    start();
    for (unsigned k = 0; k < 32; ++k) {
        unsigned pins = ENABLED | (k >= 20 ? static_cast<unsigned>(G12_DONE) : 0u);
        assert((sample(pins) & GRANTS) == 0);
    }
    assert(sample(ENABLED|G12_DONE) == ALL_OK);
}

static void asynchronous(void)
{
    const unsigned inhibit[] = {G12_RESET_N,G12_POWER,G12_WD,G12_MON,G12_ARM};
    for (unsigned i = 0; i < sizeof inhibit/sizeof inhibit[0]; ++i) {
        open_slice();
        unsigned pins = (SUPPLY | REQS | G12_DONE) ^ inhibit[i];
        assert(!(sample(pins) & GRANTS)); /* no clock */
        assert(!(sample(pins | CLOCKS) & GRANTS));
        for (unsigned j = 0; j < 110; ++j) assert(!(sample(ENABLED | G12_DONE) & GRANTS));
    }
    for (unsigned i = 0; i < 8; ++i) {
        open_slice();
        unsigned value = sample(SUPPLY | G12_DONE | (i << 6));
        assert((value & GRANTS) == (G12_QUAL | ((i&1u)?static_cast<unsigned>(G12_A):0u) |
                                    ((i&2u)?static_cast<unsigned>(G12_B):0u) | ((i&4u)?static_cast<unsigned>(G12_GATE):0u)));
    }
    open_slice();
    for (unsigned i = 0; i < 105; ++i) {
        unsigned x = sample(SUPPLY | G12_DONE | REQS | G12_WCLOCK);
        if (i>=2) assert(!(x & GRANTS));
        if (i>=21) assert(x & G12_WFAULT);
    }
    open_slice();
    for (unsigned i = 0; i < 105; ++i) {
        unsigned x = sample(SUPPLY | G12_DONE | REQS | G12_CLOCK);
        if (i>=2) assert(!(x & GRANTS));
        if (i>=21) assert(x & G12_FAULT);
    }
    /* Counterexample: two stopped clocks during a high slot cannot time out. */
    open_slice();
    for (unsigned i = 0; i < 150; ++i) assert(sample(SUPPLY | REQS | G12_DONE) == ALL_OK);
    assert(!sample(0));
    for (unsigned i = 0; i < 110; ++i) assert(!sample(ENABLED | G12_ARM));
}

static uint32_t next_random(uint32_t s)
{
    s ^= s<<13;
    s ^= s>>17;
    return s ^ (s<<5);
}

int main(int argc, char **argv)
{
    vectors = argc==2 && !strcmp(argv[1],"--vectors");
    if (argc != (vectors ? 2 : 1)) return 2;
    sweep();
    asynchronous();
    uint32_t seed = UINT32_C(0x7c914a67);
    for (unsigned trial=0; trial<500; ++trial) {
        start();
        unsigned mark=0;
        for (unsigned k=0; k<220; ++k) {
            seed = next_random(seed);
            unsigned other = seed >> 16;
            if (k%50u == 21 || (seed & 255u) == 73u) mark ^= G12_DONE;
            unsigned pins = SUPPLY | CLOCKS | mark | (other & REQS);
            if ((seed & 31u)==0u) pins ^= 1u << (other%11u);
            sample(pins);
        }
    }
    for (unsigned mask=0; mask<=G12_ALL; ++mask) {
        open_slice();
        sample(mask);
        sample(ENABLED | G12_DONE);
    }
    assert(g12_drive(NULL,0) == (G12_FAULT | G12_WFAULT));
    assert(g12_drive(&model,2048) == (G12_FAULT | G12_WFAULT));
    if (fflush(stdout) || ferror(stdout)) return 4;
    fprintf(stderr,"guard observations %u. Dual-clock high freeze retained.\n",observations);
    return 0;
}
