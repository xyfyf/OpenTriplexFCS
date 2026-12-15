/* Exercise RAM slot records only. Never read or program a device. */
#include "load10.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr,"load10:%d: %s\n",__LINE__,#x); exit(EXIT_FAILURE); \
} } while (0)

static L10Config update(uint32_t rev)
{
    L10Config c=l10_default();
    c.revision=rev;
    return c;
}

/* A simulated restart retains only the 128-byte store. */
static L10Boot restart(L10Store *store, uint32_t rev, bool trial)
{
    L10Boot b={0};
    CHECK(l10_boot(store,&b));
    CHECK(b.running && b.trial==trial && b.selected.revision==rev);
    CHECK(l10_compatible(&b.selected));
    return b;
}

static void deny(L10Store *s, L10Boot *b, L10Config c)
{
    L10Store saved=*s;
    CHECK(!l10_stage(s,b,&c,L10_SLOT_BYTES));
    CHECK(!memcmp(&saved,s,sizeof saved));
}

static void compatibility(void)
{
    L10Store s={0};
    L10Boot b={0};
    CHECK(!l10_boot(&s,&b));
    CHECK(!l10_compatible(NULL));
    CHECK(!l10_factory(NULL,&b) && !l10_factory(&s,NULL));
    CHECK(!l10_boot(NULL,&b) && !l10_boot(&s,NULL));
    CHECK(!l10_accept(&s,&b) && !l10_accept(NULL,&b) && !l10_accept(&s,NULL));
    CHECK(l10_factory(&s,&b));
    CHECK(!l10_factory(&s,&b));
    CHECK(!l10_stage(&s,&b,NULL,L10_SLOT_BYTES));
    const uint8_t crc_le[4]={0x9b,0x0c,0x2d,0x68};
    /* Reference CRC from an independent zlib calculation. */
    CHECK(!memcmp(s.slot[0]+44,crc_le,4));
    CHECK(!memcmp(s.slot[0],"L10C",4));
    L10Config c=update(2u);
    c.profile=610u; deny(&s,&b,c);
    c=update(2u); c.image_id++; deny(&s,&b,c);
    c=update(2u); c.software++; deny(&s,&b,c);
    c=update(2u); c.mass_kg=2500u; deny(&s,&b,c);
    c=update(2u); c.period_us=4999u; deny(&s,&b,c);
    c=update(2u); c.cap_N=9999u; deny(&s,&b,c);
    deny(&s,&b,update(1u)); deny(&s,&b,update(0u));
    c=update(2u);
    CHECK(!l10_stage(&s,&b,&c,L10_SLOT_BYTES+1u));
    b=restart(&s,1u,false);
    CHECK(b.active==0u && b.selected.mass_kg==2400u && b.selected.cap_N==10000u);
    CHECK(b.selected.profile==810u && b.selected.period_us==5000u);
    deny(&s,&b,c);
    CHECK(!l10_boot(&s,&b) && !l10_factory(&s,&b) && !l10_accept(&s,&b));
}

static void lifecycle(void)
{
    L10Boot off={0};
    L10Store s={0};
    CHECK(l10_factory(&s,&off));
    L10Config c=update(2u);
    CHECK(l10_stage(&s,&off,&c,L10_SLOT_BYTES));
    deny(&s,&off,update(3u)); /* trial already pending */
    L10Boot b=restart(&s,2u,true);
    deny(&s,&b,update(3u));
    CHECK(!l10_boot(&s,&b));
    b.selected.revision=3u;
    CHECK(!l10_accept(&s,&b));
    (void)restart(&s,1u,false); /* no confirmation */
    deny(&s,&off,update(2u));
    c=update(3u);
    CHECK(l10_stage(&s,&off,&c,L10_SLOT_BYTES));
    b=restart(&s,3u,true);
    CHECK(l10_accept(&s,&b) && !b.trial && !l10_accept(&s,&b));
    deny(&s,&b,update(4u));
    b=restart(&s,3u,false);
    CHECK(b.active==1u);
    c=update(4u);
    CHECK(l10_stage(&s,&off,&c,L10_SLOT_BYTES));
    b=restart(&s,4u,true);
    CHECK(b.active==0u && l10_accept(&s,&b));
    (void)restart(&s,4u,false);
    L10Store duplicate=s;
    memcpy(duplicate.slot[1],duplicate.slot[0],L10_SLOT_BYTES);
    CHECK(!l10_boot(&duplicate,&off));
    /* Flip every single bit in the new confirmed slot. Recover only the
     * previous confirmed revision, never a fresh trial of the damaged one. */
    for (unsigned i=0; i<L10_SLOT_BYTES; ++i) {
        for (unsigned j=0; j<8u; ++j) {
            L10Store bad=s;
            bad.slot[0][i]^=(uint8_t)(1u<<j);
            (void)restart(&bad,3u,false);
            bad.slot[1][0]^=1u;
            CHECK(!l10_boot(&bad,&off));
        }
    }
}

static void torn_writes(void)
{
    L10Store base={0};
    L10Boot off={0};
    CHECK(l10_factory(&base,&off));
    for (uint32_t rev=2u; rev<=3u; ++rev) {
        L10Config next=update(rev);
        for (size_t n=0; n<L10_SLOT_BYTES; ++n) {
            L10Store cut=base;
            CHECK(!l10_stage(&cut,&off,&next,n));
            (void)restart(&cut,rev-1u,false);
        }
        CHECK(l10_stage(&base,&off,&next,L10_SLOT_BYTES));
        L10Store staged=base;
        L10Boot trial=restart(&base,rev,true);
        L10Store tried=base;
        CHECK(l10_accept(&base,&trial));
        for (size_t n=1; n<4u; ++n) {
            L10Store cut=staged;
            memcpy(cut.slot[trial.active]+52,tried.slot[trial.active]+52,n);
            (void)restart(&cut,rev-1u,false);
            cut=tried;
            memcpy(cut.slot[trial.active]+56,base.slot[trial.active]+56,n);
            (void)restart(&cut,rev-1u,false);
        }
        (void)restart(&base,rev,false);
    }
}

int main(void)
{
    CHECK(l10_startup());
    compatibility();
    lifecycle();
    torn_writes();
    puts("load10: host checks passed, 128 short stages, 12 partial markers, 512 bit flips");
    return 0;
}
