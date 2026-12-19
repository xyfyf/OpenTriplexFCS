/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Three independent RAM parameter stores. No firmware or device access. */
#include "load10.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr,"load10_triplex:%d: %s\n",__LINE__,#x); exit(EXIT_FAILURE); \
} } while (0)

/* 0..63 are short write budgets. The two full writes differ at acceptance. */
enum { LANES=3, UNCONFIRMED=L10_SLOT_BYTES, CONFIRMED=UNCONFIRMED+1 };
typedef struct { L10Store store; L10Boot boot; } Lane;

/* Independent expectation from the actual volatile boot selections. */
static bool agrees(const Lane lanes[LANES], uint32_t planned)
{
    for (unsigned i=0; i<LANES; ++i) {
        const L10Boot *b=&lanes[i].boot;
        if (!b->running || b->trial || b->active>=L10_NONE ||
            !l10_compatible(&b->selected) || b->selected.revision!=planned)
            return false;
    }
    return true;
}

/* Simulated power loss clears only this lane's volatile state. */
static void restart(Lane *lane, uint32_t expected, bool trial)
{
    lane->boot=L10Boot{};
    CHECK(l10_boot(&lane->store,&lane->boot));
    CHECK(lane->boot.running && lane->boot.trial==trial);
    CHECK(lane->boot.active<L10_NONE && l10_compatible(&lane->boot.selected));
    CHECK(lane->boot.selected.revision==expected);
}

static void stage(Lane *lane, uint32_t revision, unsigned outcome)
{
    L10Config cfg=l10_default();
    cfg.revision=revision;
    bool full=outcome>=UNCONFIRMED;
    size_t budget=full ? static_cast<size_t>(L10_SLOT_BYTES) : outcome;
    lane->boot=L10Boot{};
    CHECK(l10_stage(&lane->store,&lane->boot,&cfg,budget)==full);
    restart(lane,full ? revision : revision-1u,full);
}

static void confirm(Lane *lane)
{
    CHECK(l10_accept(&lane->store,&lane->boot));
    CHECK(!lane->boot.trial);
}

/* Every ordered triple uses three fresh copies of the same confirmed base.
 * Return the observed number of lanes on the new revision after restart. */
static unsigned run_case(const L10Store *base, uint32_t revision,
                         const unsigned outcome[LANES], Lane lanes[LANES])
{
    unsigned full=0u, accepted=0u, observed=0u;
    for (unsigned i=0; i<LANES; ++i) {
        lanes[i].store=*base;
        stage(&lanes[i],revision,outcome[i]);
        if (outcome[i]>=UNCONFIRMED) ++full;
    }
    CHECK(!agrees(lanes,revision)); /* even three matching trials */
    CHECK(agrees(lanes,revision-1u)==(full==0u));
    for (unsigned i=0; i<LANES; ++i) {
        if (outcome[i]==CONFIRMED) {
            confirm(&lanes[i]);
            ++accepted;
        }
    }
    CHECK(agrees(lanes,revision)==(accepted==LANES));
    L10Triplex stores;
    for (unsigned i=0; i<LANES; ++i) stores.lane[i]=lanes[i].store;
    L10Review review=l10_review(&stores,revision);
    CHECK(!review.unavailable && !review.trial);
    for (unsigned i=0; i<LANES; ++i) {
        uint32_t expected=outcome[i]==CONFIRMED ? revision : revision-1u;
        CHECK(review.revision[i]==expected);
        CHECK(((review.mismatch>>i)&1u)==(expected!=revision));
        CHECK(!memcmp(&stores.lane[i],&lanes[i].store,sizeof stores.lane[i]));
        restart(&lanes[i],expected,false);
        if (lanes[i].boot.selected.revision==revision) ++observed;
    }
    CHECK(agrees(lanes,revision)==(accepted==LANES));
    CHECK(review.matches==agrees(lanes,revision));
    CHECK(agrees(lanes,revision-1u)==(accepted==0u));
    return observed;
}

static void recovery(const L10Store *factory)
{
    Lane lanes[LANES];
    const unsigned split[LANES]={CONFIRMED,CONFIRMED,UNCONFIRMED};
    CHECK(run_case(factory,2u,split,lanes)==2u);
    CHECK(!agrees(lanes,2u) && !agrees(lanes,1u));
    printf("load10_triplex: booted [%u,%u,%u] rejected, ",
           (unsigned)lanes[0].boot.selected.revision,
           (unsigned)lanes[1].boot.selected.revision,
           (unsigned)lanes[2].boot.selected.revision);

    /* Lane 2 already tried revision 2. Stage a higher revision on all three. */
    L10Config retry=l10_default();
    retry.revision=2u;
    lanes[2].boot=L10Boot{};
    CHECK(!l10_stage(&lanes[2].store,&lanes[2].boot,&retry,L10_SLOT_BYTES));
    for (unsigned i=0; i<LANES; ++i) {
        stage(&lanes[i],3u,CONFIRMED);
        confirm(&lanes[i]);
        restart(&lanes[i],3u,false);
    }
    CHECK(lanes[0].boot.active!=lanes[2].boot.active);
    CHECK(agrees(lanes,3u) && !agrees(lanes,2u));
    puts("confirmed [3,3,3] accepted on different slot indices");

    /* Isolate each rejection condition by perturbing one snapshot. */
    L10Boot saved=lanes[1].boot;
    lanes[1].boot.running=false;
    CHECK(!agrees(lanes,3u));
    lanes[1].boot=saved;
    lanes[1].boot.active=L10_NONE;
    CHECK(!agrees(lanes,3u));
    lanes[1].boot=saved;
    lanes[1].boot.selected.period_us++;
    CHECK(!agrees(lanes,3u));
}

int main(void)
{
    Lane base={}, lanes[LANES];
    unsigned count[LANES+1]={};
    CHECK(l10_factory(&base.store,&base.boot));
    recovery(&base.store);
    for (uint32_t revision=2u; revision<=3u; ++revision) {
        for (unsigned a=0; a<=CONFIRMED; ++a)
            for (unsigned b=0; b<=CONFIRMED; ++b)
                for (unsigned c=0; c<=CONFIRMED; ++c) {
                    const unsigned outcome[LANES]={a,b,c};
                    ++count[run_case(&base.store,revision,outcome,lanes)];
                }
        /* Advance the confirmed base to exercise the opposite slot. */
        stage(&base,revision,CONFIRMED);
        confirm(&base);
        restart(&base,revision,false);
        CHECK(base.boot.active==(revision==2u ? 1u : 0u));
    }
    /* Per lane, 64 short writes and one unconfirmed trial keep the old
     * revision. One confirmed trial keeps the new revision. */
    CHECK(count[0]==2u*65u*65u*65u);
    CHECK(count[1]==2u*3u*65u*65u);
    CHECK(count[2]==2u*3u*65u);
    CHECK(count[3]==2u);
    unsigned mixed=count[1]+count[2];
    printf("load10_triplex: cases=%u old=%u mixed=%u new=%u\n",
           count[0]+mixed+count[3],count[0],mixed,count[3]);
    return 0;
}
