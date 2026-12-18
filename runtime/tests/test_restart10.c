/* SPDX-License-Identifier: GPL-3.0-or-later
 * Only RAM snapshots and the in-memory hover simulator are exercised. */
#include "triplex10.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static T10Run rig;
static const T10Input first={0};

static void stage(L10Store *store,uint32_t revision)
{
    L10Boot off={0};
    L10Config cfg=l10_default();
    cfg.revision=revision;
    assert(l10_stage(store,&off,&cfg,L10_SLOT_BYTES));
}

static unsigned try_update(L10Store *store,bool confirm)
{
    L10Boot boot={0};
    assert(l10_boot(store,&boot)&&boot.trial);
    if(confirm)assert(l10_accept(store,&boot));
    return boot.active;
}

static void stopped(const L10Triplex *s,uint32_t planned,
                    unsigned missing,unsigned trial,unsigned mismatch)
{
    L10Review r;
    assert(!t10_init_from_stores(&rig,s,planned,&r));
    assert(!r.matches&&r.unavailable==missing&&r.trial==trial&&r.mismatch==mismatch);
    assert(!rig.started&&rig.terminal==T10_BOOT);
    assert(t10_step(&rig,&first)==T10_BOOT);
    assert(t11_step(&rig,&first,NULL)==T10_BOOT);
    assert(t11_pad_step(&rig,&first,NULL,NULL,0)==T10_BOOT);
    assert(!rig.count&&!rig.sink.committed&&!rig.allocator.next);
}

static void started(const L10Triplex *s,uint32_t planned)
{
    L10Review r;
    assert(t10_init_from_stores(&rig,s,planned,&r));
    assert(r.matches&&!r.unavailable&&!r.trial&&!r.mismatch);
    for(unsigned i=0;i<L10_LANES;++i)assert(r.revision[i]==planned);
    assert(rig.started&&!rig.count&&!rig.sink.committed);
    assert(t10_step(&rig,&first)==T10_OK&&rig.sink.committed==1u);
}

int main(void)
{
    L10Triplex all={0};
    assert(!t10_init_from_stores(NULL,&all,1u,NULL));
    stopped(NULL,1u,7u,0u,0u);
    stopped(&all,1u,7u,0u,0u);
    for(unsigned i=0;i<L10_LANES;++i){
        L10Boot off={0};
        assert(l10_factory(&all.lane[i],&off));
    }
    started(&all,1u);
    stopped(&all,0u,0u,0u,7u); /* reject even after an earlier run committed */
    stopped(&all,2u,0u,0u,7u);
    for(unsigned i=0;i<L10_LANES;++i)stage(&all.lane[i],2u);
    L10Triplex pending=all;
    stopped(&all,2u,0u,7u,0u); /* three equal revisions, three fresh trials */
    stopped(&all,1u,0u,7u,7u);
    assert(!t10_init_from_stores(&rig,&all,2u,NULL));
    assert(!memcmp(&pending,&all,sizeof all));

    L10Triplex split=all;
    assert(try_update(&split.lane[0],true)==1u);
    assert(try_update(&split.lane[1],true)==1u);
    assert(try_update(&split.lane[2],false)==1u);
    stopped(&split,2u,0u,0u,4u);
    stopped(&split,1u,0u,0u,3u);
    for(unsigned i=0;i<L10_LANES;++i){
        stage(&split.lane[i],3u);
        assert(try_update(&split.lane[i],true)==(i==2u?1u:0u));
    }
    started(&split,3u);
    /* A single damaged selected record falls back to revision 1 locally,
     * yet still prevents a run planned for revision 2. */
    for(unsigned i=0;i<L10_LANES;++i)assert(try_update(&all.lane[i],true)==1u);
    started(&all,2u);
    unsigned count=0;
    for(unsigned i=0;i<L10_LANES;++i){
        for(unsigned bit=0;bit<8u*L10_SLOT_BYTES;++bit){
            L10Triplex fault=all;
            fault.lane[i].slot[1][bit/8u]^=(uint8_t)(1u<<(bit%8u));
            stopped(&fault,2u,0u,0u,1u<<i);
            assert(l10_review(&fault,2u).revision[i]==1u);
            ++count;
        }
    }
    assert(count==1536u);
    all.lane[0]=(L10Store){0};
    all.lane[1]=pending.lane[1];
    stopped(&all,1u,1u,2u,6u);
    puts("restart10: 1536 single-bit faults stopped before frame zero");
    return 0;
}
