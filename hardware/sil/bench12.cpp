/* SPDX-License-Identifier: GPL-3.0-or-later
 * Ten independent in-memory receive queues, one simulated commit barrier.
 * The aircraft, voter software and release reference remain shared. */
#include "bench12.h"
#include <string.h>

constexpr unsigned RUN_PINS=G12_RESET_N|G12_POWER|G12_WD|G12_MON|G12_CLOCK|G12_WCLOCK;
typedef struct {
    B12Fabric *next;
    const B12Faults *inject;
    B12Report *report;
} Exchange;

const char *b12_reason(unsigned status)
{
    static const char *const names[]={"OK","INVALID","FLIGHT","NO_PAIR","SPLIT","CHECKBACK","ENCODING"};
    return status<=B12_ENCODING?names[status]:"UNKNOWN";
}

void b12_defaults(B12Faults *f)
{
    if(!f)return;
    *f=B12Faults{.completion={20,20,20},.freeze_at=33,.delay_us={100,200}};
}

static bool domain(const B12Faults *f)
{
    if(!f||f->freeze_at>=G12_PERIOD)return false;
    unsigned masks=f->power_loss|f->monitor_veto|f->slow_watchdog|f->missing_done|
        f->freeze_clock|f->freeze_witness|f->skip_clock|f->skip_witness|f->blind_echo|f->false_echo;
    for(unsigned l=0;l<N12_LANES;l++)if(f->completion[l]>=G12_PERIOD)return false;
    for(unsigned j=0;j<N12_PATHS;j++){
        if(f->delay_us[j]>100000u)return false;
        masks|=f->silence[j]|f->corrupt[j]|f->replay[j]|f->old_epoch[j]|f->conflict[j]|f->repeat[j];
        for(unsigned k=0;k<N12_ENDS;k++)masks|=f->cut[k][j];
    }
    for(unsigned k=0;k<N12_ENDS;k++)
        if(f->rx_offset_us[k]<-3000||f->rx_offset_us[k]>3000)return false;
    return masks<=7u;
}

bool b12_init(B12Run *s,const F11World *world,uint32_t epoch)
{
    if(!s)return false;
    *s=B12Run{};
    if(!world||!epoch||!m11_init(&s->flight,world))return false;
    s->fabric.epoch=epoch;
    for(unsigned l=0;l<N12_LANES;l++){
        G12State *g=s->fabric.guard+l;
        if(g12_drive(g,0)||g12_drive(g,RUN_PINS)||g12_drive(g,RUN_PINS|G12_ARM)||
           g->fast.mode!=G12_RUNNING||g->independent.mode!=G12_RUNNING)return false;
    }
    return true;
}

/* Both clock edges advance the reference model by one slot when present.
 * A failed high echo after the release slot cannot withdraw a sent packet.
 * It can inhibit a later release, provided the return is trustworthy. */
static unsigned drive_lane(Exchange *e,unsigned lane,unsigned eligible)
{
    B12Fabric *s=e->next;
    B12Report *r=e->report;
    const B12Faults *f=e->inject;
    const unsigned bit=1u<<lane;
    unsigned release=G12_PERIOD;
    for(unsigned k=0;k<G12_PERIOD;k++){
        if(k==f->freeze_at){
            s->stopped|=f->freeze_clock&bit;
            s->witness_stopped|=f->freeze_witness&bit;
        }
        unsigned pins=G12_RESET_N;
        if(!(s->off&bit))pins|=G12_POWER;
        if(!(f->slow_watchdog&bit))pins|=G12_WD;
        if(!((s->latched_echo|f->monitor_veto)&bit))pins|=G12_MON;
        if(!(s->stopped&bit)&&!(k==10u&&(f->skip_clock&bit)))pins|=G12_CLOCK;
        if(!(s->witness_stopped&bit)&&!(k==10u&&(f->skip_witness&bit)))pins|=G12_WCLOCK;
        if(k==f->completion[lane]&&!((f->missing_done|s->off)&bit))s->mark^=bit;
        if(s->mark&bit)pins|=G12_DONE;
        if(eligible&bit)pins|=G12_REQ_A|G12_REQ_B;
        unsigned out=g12_drive(&s->guard[lane],pins);
        if(out&G12_FAULT)r->fast_fault|=bit;
        if(out&G12_WFAULT)r->window_fault|=bit;
        bool permit=(out&(G12_A|G12_B))!=0;
        bool inside=k>=G12_OPEN&&k<G12_CLOSE;
        bool read=(f->false_echo&bit)?!permit:permit;
        if(permit&&!inside)r->stale_grant|=bit;
        if((read!=permit||(read&&!inside))&&!(f->blind_echo&bit)){
            s->latched_echo|=bit;
            r->echo_fault|=bit;
        }
        if(read&&!permit)r->uncommanded|=bit;
        if(permit&&inside&&release==G12_PERIOD){
            release=k;
            if(out&G12_A)r->permits[0]|=bit;
            if(out&G12_B)r->permits[1]|=bit;
        }
    }
    return release;
}

static void account(B12Report *r,N12Inbox *rx,unsigned src,unsigned j,uint32_t t,const N12Packet *wire)
{
    unsigned code=n12_receive(rx,src,j,t,wire->b,sizeof wire->b);
    if(code==N12_OK){
        ++r->accepted;
        r->valid_path[j]|=1u<<src;
    }else{
        ++r->rejected[code];
        r->rejected_mask|=1u<<src;
    }
}

static bool send_path(Exchange *e,N12Inbox rx[10],const M11Offer *p,unsigned lane,
                      unsigned path,unsigned slot,bool stale)
{
    B12Fabric *s=e->next;
    B12Report *r=e->report;
    const B12Faults *f=e->inject;
    const unsigned bit=1u<<lane;
    if(!(r->permits[path]&bit))return true;
    uint32_t t=r->frame*N12_PERIOD_US+slot*100u;
    N12Origin origin={s->epoch,r->frame,t,lane,path};
    N12Packet current;
    if(!n12_pack(&origin,p,&current))return false;
    N12Packet wire=current;
    if(stale||(f->replay[path]&bit)){
        if(s->history_valid[path]&bit)wire=s->history[lane][path];
        else {r->lost+=N12_ENDS;return true;}
        if(stale)r->repeated_grant|=bit;
    }else{
        s->history[lane][path]=current;
        s->history_valid[path]|=bit;
        if(f->old_epoch[path]&bit)origin.epoch=origin.epoch==1u?2u:origin.epoch-1u;
        M11Offer altered=*p;
        if(f->conflict[path]&bit)altered.command.thrust[0]+=
            altered.command.thrust[0]>6999.?-1.:1.;
        if(!n12_pack(&origin,&altered,&wire))return false;
    }
    if(f->corrupt[path]&bit)wire.b[190]^=0x40;
    for(unsigned k=0;k<N12_ENDS;k++){
        if((f->silence[path]|f->cut[k][path])&bit){r->lost++;continue;}
        int64_t arrival=(int64_t)t+f->delay_us[path]+f->queued_us[k][path][lane]+f->rx_offset_us[k];
        /* t >= 3200, offset >= -3000 and mission length is bounded. */
        account(r,rx+k,lane,path,(uint32_t)arrival,&wire);
        if(f->repeat[path]&bit)account(r,rx+k,lane,path,(uint32_t)arrival,&wire);
    }
    return true;
}

static bool agrees(const M11Receipt *x,const M11Receipt *y)
{
    return x->ballot.observed==y->ballot.observed&&x->ballot.votes==y->ballot.votes&&
           x->ballot.selected==y->ballot.selected&&x->ballot.pairs==y->ballot.pairs&&
           m11_commands_equal(&x->delivered,&y->delivered);
}

static bool exchange(void *ctx,unsigned frame,unsigned eligible,
                     const M11Offer offers[3],M11Receipt *receipt)
{
    auto *e=static_cast<Exchange *>(ctx);
    B12Fabric *s=e->next;
    B12Report *r=e->report;
    N12Inbox rx[N12_ENDS];
    if(frame!=s->commits||frame!=r->frame)return false;
    for(unsigned k=0;k<N12_ENDS;k++)if(!n12_open(rx+k,s->epoch,frame))return false;
    r->proposals=eligible;
    unsigned frozen=s->stopped&s->witness_stopped;
    for(unsigned i=0;i<N12_LANES;i++){
        unsigned l=e->inject->reverse_order?N12_LANES-1u-i:i;
        unsigned slot=drive_lane(e,l,eligible);
        if(slot==G12_PERIOD)continue;
        for(unsigned j=0;j<N12_PATHS;j++){
            unsigned path=e->inject->reverse_order?1u-j:j;
            if(!send_path(e,rx,offers+l,l,path,slot,!!(frozen&(1u<<l)))){
                r->cause=B12_ENCODING;
                return false;
            }
        }
    }
    for(unsigned k=0;k<N12_ENDS;k++){
        unsigned bit=1u<<k;
        r->conflict_mask|=rx[k].conflict;
        r->observed[k]=(rx[k].path_seen[0]|rx[k].path_seen[1])&~rx[k].conflict;
        if(!n12_decide(rx+k,s->last+k)){r->no_pair|=bit;continue;}
        const M11Receipt *item=s->last+k;
        r->selected[k]=item->ballot.selected;
        r->voted[k]=item->ballot.votes;
        if(!r->destinations)*receipt=*item;
        else if(!agrees(item,receipt))r->disagreement|=bit;
        r->destinations|=bit;
    }
    if(r->no_pair){r->cause=B12_NO_PAIR;return false;}
    if(r->disagreement){r->cause=B12_SPLIT;return false;}
    r->eligible=receipt->ballot.observed;
    return true;
}

static bool overlaps(const B12Run *bank,const void *p,size_t bytes)
{
    uintptr_t a=(uintptr_t)bank,b=(uintptr_t)p;
    return p&&(a<=b?b-a<sizeof *bank:a-b<bytes);
}

/* The in-place API needs a scratch fabric. A partition stages directly
 * in its inactive fabric and restores it on a rejected exchange. */
static unsigned advance(const B12Run *live,B12Run *s,B12Fabric *next,
                        const M11Input *u,const B12Faults *f)
{
    if(!live||!live->flight.initialized||!live->fabric.epoch||live->fabric.off>7u||
       overlaps(live,u,sizeof *u)||overlaps(s,u,sizeof *u)||
       overlaps(live,f,sizeof *f)||overlaps(s,f,sizeof *f))return B12_INVALID;
    if(live->terminal){
        if(!live->report.cause||live->report.cause>B12_ENCODING)return B12_INVALID;
        if(s!=live)memcpy(s,live,sizeof *s);
        return live->report.cause;
    }
    B12Report r={.frame=live->flight.next};
    for(unsigned k=0;k<N12_ENDS;k++)r.selected[k]=M11_NONE;
    if(!domain(f)||!u||u->frame!=live->fabric.commits||u->frame!=r.frame){
        if(s!=live)memcpy(s,live,sizeof *s);
        r.cause=B12_INVALID;
        s->terminal=true;
        s->report=r;
        return r.cause;
    }
    memcpy(next,&live->fabric,sizeof *next);
    next->off|=f->power_loss;
    Exchange e={next,f,&r};
    M11Network link={next->off,&e,exchange};
    r.control=s==live?m11_step_connected(&s->flight,u,&link):m11_prepare(&live->flight,&s->flight,u,&link);
    r.phase=s->flight.last.phase;
    if(r.control==M11_OK){
        next->commits++;
        if(s==live)s->fabric=*next;
        r.committed=true;
    }else{
        if(s!=live)memcpy(&s->fabric,&live->fabric,sizeof s->fabric);
        if(!r.cause)r.cause=r.control==M11_DELIVERY?B12_CHECKBACK:B12_FLIGHT;
    }
    s->terminal=!r.committed;
    s->report=r;
    return r.cause;
}

unsigned b12_step(B12Run *s,const M11Input *u,const B12Faults *f)
{
    B12Fabric next;
    return advance(s,s,&next,u,f);
}

unsigned b12_prepare(const B12Run *live,B12Run *pending,const M11Input *u,const B12Faults *f)
{
    if(!live||!pending||overlaps(live,pending,sizeof *pending))return B12_INVALID;
    return advance(live,pending,&pending->fabric,u,f);
}
