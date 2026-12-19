/* RAM-only dual-slot configuration simulation. No real storage or I/O. */
#include "load10.h"
#include <string.h>

enum { CRC_AT = 44, COMMIT_AT = 48, TRIED_AT = 52, ACCEPTED_AT = 56 };
#define MAGIC UINT32_C(0x4330314c) /* "L10C" */
#define SCHEMA UINT32_C(1)
#define COMMIT UINT32_C(0x456e4431)
#define TRIED UINT32_C(0x54525931)
#define ACCEPTED UINT32_C(0x4f4b2131)
#define IMAGE UINT32_C(0x54363130) /* synthetic image label only */
#define SOFTWARE UINT32_C(10)

typedef struct {
    L10Config cfg;
    uint32_t generation;
    bool pending, attempted, confirmed;
} Record;

static void put(uint8_t *p, uint32_t x)
{
    for (unsigned j=0; j<4u; ++j) p[j]=(uint8_t)(x>>(8u*j));
}

static uint32_t get(const uint8_t *p)
{
    uint32_t x=0u;
    for (unsigned j=0; j<4u; ++j) x|=(uint32_t)p[j]<<(8u*j);
    return x;
}

static uint32_t crc32(const uint8_t *p, unsigned n)
{
    uint32_t x=UINT32_MAX;
    for (unsigned i=0; i<n; ++i) {
        x^=p[i];
        for (unsigned j=0; j<8u; ++j)
            x=(x>>1)^((x&1u)?UINT32_C(0xedb88320):0u);
    }
    return ~x;
}

L10Config l10_default(void)
{
    return L10Config{IMAGE,810u,SOFTWARE,2400u,5000u,10000u,1u};
}

bool l10_compatible(const L10Config *c)
{
    return c && c->image_id==IMAGE && c->profile==810u && c->software==SOFTWARE &&
           c->mass_kg==2400u && c->period_us==5000u && c->cap_N==10000u &&
           c->revision!=0u;
}

static void encode(uint8_t p[L10_SLOT_BYTES], const L10Config *c,
                   uint32_t generation, bool factory)
{
    put(p,MAGIC); put(p+4,SCHEMA); put(p+8,generation);
    put(p+12,c->image_id); put(p+16,c->profile); put(p+20,c->software);
    put(p+24,c->mass_kg); put(p+28,c->period_us); put(p+32,c->cap_N);
    put(p+36,c->revision); put(p+40,~generation);
    uint32_t crc=crc32(p,CRC_AT);
    put(p+CRC_AT,crc);
    put(p+COMMIT_AT,COMMIT);
    put(p+TRIED_AT,factory?TRIED:0u);
    put(p+ACCEPTED_AT,factory?ACCEPTED:0u);
    put(p+60,~crc);
}

static Record read_slot(const uint8_t *p)
{
    Record none={};
    uint32_t gen=get(p+8), crc=get(p+CRC_AT);
    if (get(p)!=MAGIC || get(p+4)!=SCHEMA || !gen || get(p+40)!=~gen ||
        get(p+COMMIT_AT)!=COMMIT || get(p+60)!=~crc || crc32(p,CRC_AT)!=crc)
        return none;
    L10Config c={get(p+12),get(p+16),get(p+20),get(p+24),
                 get(p+28),get(p+32),get(p+36)};
    if (!l10_compatible(&c)) return none;
    uint32_t tried=get(p+TRIED_AT), accepted=get(p+ACCEPTED_AT);
    Record r={.cfg=c,.generation=gen};
    r.pending=tried==0u && accepted==0u;
    r.attempted=tried==TRIED && accepted==0u;
    r.confirmed=tried==TRIED && accepted==ACCEPTED;
    return r.pending || r.attempted || r.confirmed ? r : none;
}

static unsigned scan(const L10Store *s, Record r[2])
{
    r[0]=read_slot(s->slot[0]); r[1]=read_slot(s->slot[1]);
    if (r[0].generation==r[1].generation) return L10_NONE;
    unsigned top=r[0].generation>r[1].generation ? 0u : 1u;
    unsigned other=1u-top;
    if (r[other].generation && r[top].cfg.revision<=r[other].cfg.revision)
        return L10_NONE;
    if (r[top].confirmed) return top;
    return r[other].confirmed ? other : static_cast<unsigned>(L10_NONE);
}

bool l10_factory(L10Store *s, L10Boot *b)
{
    if (!s || !b || b->running) return false;
    for (unsigned i=0; i<2u; ++i)
        for (unsigned j=0; j<L10_SLOT_BYTES; ++j)
            if (s->slot[i][j]!=0u) return false;
    L10Config initial=l10_default();
    encode(s->slot[0],&initial,1u,true);
    *b=L10Boot{.active=L10_NONE};
    return true;
}

bool l10_stage(L10Store *s, const L10Boot *b, const L10Config *c, size_t budget)
{
    if (!s || !b || b->running || !l10_compatible(c) || budget>L10_SLOT_BYTES)
        return false;
    Record r[2];
    unsigned good=scan(s,r);
    if (good==L10_NONE || !budget) return false;
    unsigned target=1u-good;
    uint32_t gen=r[good].generation;
    if (r[target].pending || c->revision<=r[good].cfg.revision ||
        c->revision<=r[target].cfg.revision) return false;
    if (gen<r[target].generation) gen=r[target].generation;
    if (gen==UINT32_MAX) return false;
    uint8_t bytes[L10_SLOT_BYTES];
    encode(bytes,c,gen+1u,false);
    uint8_t *dst=s->slot[target];
    /* Model invalidation before programming. Commit is written last.
     * A short budget leaves a deliberately torn inactive slot. */
    put(dst+COMMIT_AT,0u);
    for (size_t n=0; n<budget; ++n) {
        size_t pos=n<48u ? n : n<60u ? n+4u : n-12u;
        dst[pos]=bytes[pos];
    }
    return budget==L10_SLOT_BYTES;
}

bool l10_boot(L10Store *s, L10Boot *b)
{
    if (!s || !b || b->running) return false;
    Record r[2];
    unsigned good=scan(s,r);
    if (good==L10_NONE) return false;
    unsigned other=1u-good;
    bool trial=r[other].pending && r[other].generation>r[good].generation;
    unsigned active=trial ? other : good;
    if (trial) put(s->slot[active]+TRIED_AT,TRIED);
    *b=L10Boot{.active=active,.running=true,.trial=trial,.selected=r[active].cfg};
    return true;
}

bool l10_accept(L10Store *s, L10Boot *b)
{
    if (!s || !b || !b->running || !b->trial || b->active>=2u ||
        !l10_compatible(&b->selected)) return false;
    Record r[2];
    unsigned good=scan(s,r);
    unsigned id=b->active;
    if (good==L10_NONE || good==id || !r[id].attempted ||
        r[id].generation<=r[good].generation ||
        r[id].cfg.revision!=b->selected.revision) return false;
    put(s->slot[id]+ACCEPTED_AT,ACCEPTED);
    b->trial=false;
    return true;
}

L10Review l10_review(const L10Triplex *stores, uint32_t planned)
{
    L10Review r={};
    for (unsigned i=0; i<L10_LANES; ++i) {
        const unsigned bit=1u<<i;
        if (!stores) {
            r.unavailable|=bit;
            continue;
        }
        /* Booting a pending record writes TRIED. Work on a private copy
         * so a rejected review cannot silently advance a subsequent one. */
        L10Store snapshot=stores->lane[i];
        L10Boot b={};
        if (!l10_boot(&snapshot,&b) || !b.running || b.active>=L10_NONE ||
            !l10_compatible(&b.selected)) {
            r.unavailable|=bit;
            continue;
        }
        r.revision[i]=b.selected.revision;
        if (b.trial) r.trial|=bit;
        if (r.revision[i]!=planned) r.mismatch|=bit;
    }
    r.matches=planned!=0u && !(r.unavailable|r.trial|r.mismatch);
    return r;
}

bool l10_startup(void)
{
    L10Triplex stores={};
    for (unsigned i=0; i<L10_LANES; ++i) {
        L10Boot b={};
        if (!l10_factory(&stores.lane[i],&b)) return false;
    }
    return l10_review(&stores,1u).matches;
}
