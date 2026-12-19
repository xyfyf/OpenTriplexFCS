/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "bench12.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Test assertions required
#endif

static B12Run rig;
static M11Run direct;
static M11Input input;
static B12Faults fault;
static B12Run pending;
static unsigned char snapshot[sizeof rig];

static void reset(void)
{
    input=M11Input{.substeps=2,.cruise_mps=62.};
    f11_defaults(&input.world);
    assert(b12_init(&rig,&input.world,91));
    assert(m11_init(&direct,&input.world));
    b12_defaults(&fault);
}

static void advance(void)
{
    unsigned code=b12_step(&rig,&input,&fault);
    if(code)fprintf(stderr,"failed frame %u %s %s\n",input.frame,b12_reason(code),m11_code(rig.report.control));
    assert(!code);
    assert(rig.report.committed && rig.report.destinations==1023u);
    assert(!rig.report.no_pair&&!rig.report.disagreement&&!rig.terminal);
    assert(rig.fabric.commits==input.frame+1&&rig.flight.next==rig.fabric.commits);
    for(unsigned k=0;k<10;k++){
        assert(rig.report.selected[k]==rig.flight.last.selected);
        assert(rig.report.voted[k]==rig.flight.last.votes);
        assert(m11_commands_equal(&rig.fabric.last[k].delivered,&rig.flight.last_command));
    }
    input.frame++;
}

static void refused(unsigned expected)
{
    unsigned char before[sizeof rig.fabric],body[sizeof rig.flight.plant];
    memcpy(before,&rig.fabric,sizeof before);
    memcpy(body,&rig.flight.plant,sizeof body);
    unsigned prior=rig.flight.next;
    assert(b12_step(&rig,&input,&fault)==expected);
    assert(rig.terminal&&!rig.report.committed);
    b12_defaults(&fault);
    assert(b12_step(&rig,&input,&fault)==expected); /* no continuation after terminal */
    assert(!memcmp(before,&rig.fabric,sizeof before)&&!memcmp(body,&rig.flight.plant,sizeof body));
    assert(rig.flight.next==prior);
}

/* Independent evaluations can differ in structure padding. Check state
 * values on success and byte snapshots only for copies and rollback. */
static void same_flight(const M11Run *a,const M11Run *b)
{
    assert(a->next==b->next&&!a->terminal&&!b->terminal);
    assert(a->last.frame==b->last.frame&&a->last.primary==b->last.primary);
    assert(a->last.selected==b->last.selected&&a->last.votes==b->last.votes);
    assert(m11_commands_equal(&a->last_command,&b->last_command));
    assert(m11_commands_equal(&a->plant.actual,&b->plant.actual));
    assert(!memcmp(a->plant.body.p,b->plant.body.p,sizeof b->plant.body.p));
    assert(!memcmp(a->plant.body.q,b->plant.body.q,sizeof b->plant.body.q));
    assert(!memcmp(a->plant.body.v,b->plant.body.v,sizeof b->plant.body.v));
    assert(!memcmp(a->plant.body.omega,b->plant.body.omega,sizeof b->plant.body.omega));
    assert(a->energy_kwh==b->energy_kwh&&a->quarantined==b->quarantined);
    for(unsigned l=0;l<3;l++){
        const O10NavState *x=&a->sensors[l].nav,*y=&b->sensors[l].nav;
        assert(!memcmp(x->cov,y->cov,sizeof x->cov)&&!memcmp(x->accepted,y->accepted,sizeof x->accepted));
        assert(a->law[l].steps==b->law[l].steps&&a->law[l].height_i==b->law[l].height_i);
        assert(!memcmp(a->law[l].last,b->law[l].last,sizeof a->law[l].last));
    }
}

static void rolled_back(const M11Run *live,const M11Run *trial,unsigned status)
{
    /* All bytes except the terminal code and the diagnostic record. */
    size_t start=offsetof(M11Run,terminal)+sizeof live->terminal;
    assert(!memcmp(live,trial,offsetof(M11Run,terminal)));
    assert(!memcmp((const unsigned char *)live+start,(const unsigned char *)trial+start,
                   offsetof(M11Run,last)-start));
    assert(trial->terminal==status);
    if(status)assert(trial->last.status==status&&trial->last.frame==live->next);
    else assert(!memcmp(&trial->last,&live->last,sizeof live->last));
}

enum { GOOD_RECEIPT, NO_RECEIPT, BAD_BALLOT, BAD_COMMAND };
static unsigned exchanges;
static bool probe(void *ctx,unsigned frame,unsigned eligible,const M11Offer p[3],M11Receipt *out)
{
    unsigned mode=ctx?*static_cast<const unsigned *>(ctx):static_cast<unsigned>(GOOD_RECEIPT);
    exchanges++;
    assert(frame==input.frame);
    if(mode==NO_RECEIPT)return false;
    assert(m11_pick(p,eligible,&out->ballot));
    out->delivered=p[out->ballot.selected].command;
    if(mode==BAD_BALLOT)out->ballot.votes^=1u;
    if(mode==BAD_COMMAND)out->delivered.thrust[0]+=1.;
    return true;
}

static void invalid_banks(void)
{
    /* The shifted member overlaps the bank but starts at a different,
     * correctly aligned address. Never dereference an aliased argument. */
    static union {
        B12Run bank;
        struct { double pad; B12Run bank; } shifted;
        M11Network network;
        M11Input stimulus;
        B12Faults faults;
    } dst;
    static unsigned char untouched[sizeof dst];
    reset();
    memset(&dst,0xa5,sizeof dst);
    memcpy(untouched,&dst,sizeof dst);
    memcpy(snapshot,&rig,sizeof rig);
    M11Run *live=&rig.flight,*out=&dst.bank.flight;
    M11Network link={8u,NULL,probe};
    exchanges=0;
    assert(m11_prepare(NULL,out,&input,NULL)==M11_INPUT);
    assert(m11_prepare(live,NULL,&input,NULL)==M11_INPUT);
    assert(m11_prepare(live,live,&input,NULL)==M11_INPUT);
    assert(m11_prepare(live,out,&dst.stimulus,NULL)==M11_INPUT);
    assert(m11_prepare(live,out,&input,&dst.network)==M11_INPUT);
    assert(m11_prepare(live,out,&input,&link)==M11_INPUT);
    assert(m11_step_connected(live,&input,&link)==M11_INPUT);
    link=M11Network{};
    assert(m11_prepare(live,out,&input,&link)==M11_INPUT);
    assert(m11_step_connected(live,&input,&link)==M11_INPUT);
    assert(m11_step_connected(live,&input,NULL)==M11_INPUT);
    link=M11Network{0,&live->next,probe};
    assert(m11_prepare(live,out,&input,&link)==M11_INPUT);
    assert(m11_step_connected(live,&input,&link)==M11_INPUT);
    link.context=&out->last;
    assert(m11_prepare(live,out,&input,&link)==M11_INPUT);
    assert(!exchanges);
    assert(b12_prepare(NULL,&dst.bank,&input,&fault)==B12_INVALID);
    assert(b12_prepare(&rig,NULL,&input,&fault)==B12_INVALID);
    assert(b12_prepare(&rig,&rig,&input,&fault)==B12_INVALID);
    assert(b12_prepare(&rig,&dst.bank,&dst.stimulus,&fault)==B12_INVALID);
    assert(b12_prepare(&rig,&dst.bank,&input,&dst.faults)==B12_INVALID);
    assert(!memcmp(snapshot,&rig,sizeof rig));
    rig.flight.initialized=false;
    assert(m11_prepare(live,out,&input,NULL)==M11_INPUT);
    assert(b12_prepare(&rig,&dst.bank,&input,&fault)==B12_INVALID);
    rig.flight.initialized=true;
    rig.fabric.epoch=0;
    assert(b12_prepare(&rig,&dst.bank,&input,&fault)==B12_INVALID);
    rig.fabric.epoch=91;
    rig.fabric.off=8u;
    assert(b12_prepare(&rig,&dst.bank,&input,&fault)==B12_INVALID);
    rig.fabric.off=0;
    rig.terminal=true;
    assert(b12_prepare(&rig,&dst.bank,&input,&fault)==B12_INVALID);
    assert(!memcmp(untouched,&dst,sizeof dst));
    memcpy(&dst.bank,snapshot,sizeof dst.bank);
    assert(m11_prepare(out,&dst.shifted.bank.flight,&input,NULL)==M11_INPUT);
    assert(b12_prepare(&dst.bank,&dst.shifted.bank,&input,&fault)==B12_INVALID);
    assert(!memcmp(snapshot,&dst.bank,sizeof dst.bank));
    memcpy(&dst.shifted.bank,snapshot,sizeof dst.bank);
    assert(m11_prepare(&dst.shifted.bank.flight,out,&input,NULL)==M11_INPUT);
    assert(b12_prepare(&dst.shifted.bank,&dst.bank,&input,&fault)==B12_INVALID);
    assert(!memcmp(snapshot,&dst.shifted.bank,sizeof dst.bank));
}

static void adjacent_banks(void)
{
    static B12Run bank[2];
    reset();
    memcpy(bank,&rig,sizeof rig);
    for(unsigned k=0;k<8;k++){
        B12Run *live=bank+(k&1u),*next=bank+((k+1u)&1u);
        memcpy(snapshot,live,sizeof *live);
        assert(b12_prepare(live,next,&input,&fault)==B12_OK);
        assert(!memcmp(snapshot,live,sizeof *live));
        advance();
        same_flight(&next->flight,&rig.flight);
        assert(next->fabric.commits==input.frame&&next->report.committed);
    }
    fault.cut[0][0]=fault.cut[0][1]=3;
    assert(b12_prepare(bank,bank+1,&input,&fault)==B12_NO_PAIR);
    b12_defaults(&fault);
    assert(b12_prepare(bank+1,bank,&input,&fault)==B12_NO_PAIR);
    assert(!memcmp(bank,bank+1,sizeof *bank));
}

static void prepare_mission(void)
{
    reset();
    assert(m11_step(&direct,&input)==M11_OK);
    advance();
    memcpy(snapshot,&direct,sizeof direct);
    M11Run *out=&pending.flight;
    unsigned mode;
    M11Network link={0,&mode,probe};
    exchanges=0;
    assert(m11_prepare(&direct,out,NULL,&link)==M11_INPUT&&!exchanges);
    rolled_back(&direct,out,M11_INPUT);
    for(mode=NO_RECEIPT;mode<=BAD_COMMAND;mode++){
        assert(m11_prepare(&direct,out,&input,&link)==M11_DELIVERY&&exchanges==mode);
        rolled_back(&direct,out,M11_DELIVERY);
        assert(!memcmp(snapshot,&direct,sizeof direct));
    }
    link.context=NULL;
    input.zone_extra_kw[2]=1050.;
    assert(m11_prepare(&direct,out,&input,&link)==M11_POWER&&exchanges==4u);
    rolled_back(&direct,out,M11_POWER);
    input.zone_extra_kw[2]=0.;
    assert(m11_prepare(&direct,out,&input,&link)==M11_OK&&exchanges==5u);
    assert(!memcmp(snapshot,&direct,sizeof direct));
    assert(m11_step(&direct,&input)==M11_OK);
    same_flight(out,&direct);
    assert(m11_prepare(&rig.flight,out,&input,NULL)==M11_OK);
    same_flight(out,&direct);
    input.frame++;
    mode=NO_RECEIPT;
    link.context=&mode;
    assert(m11_step_connected(&direct,&input,&link)==M11_DELIVERY&&direct.terminal==M11_DELIVERY);
    assert(m11_prepare(&direct,out,&input,&link)==M11_DELIVERY&&exchanges==6u);
    assert(!memcmp(&direct,out,sizeof direct));
}

static void rejected_bank(unsigned reason,unsigned status)
{
    assert(b12_prepare(&rig,&pending,&input,&fault)==reason);
    assert(!memcmp(snapshot,&rig,sizeof rig));
    assert(pending.terminal&&!pending.report.committed&&pending.report.cause==reason);
    assert(pending.report.frame==input.frame&&pending.report.control==status);
    assert(!memcmp(&pending.fabric,&rig.fabric,sizeof rig.fabric));
    rolled_back(&rig.flight,&pending.flight,status);
    b12_defaults(&fault);
}

static void prepare_bench(void)
{
    reset();
    advance();
    memcpy(snapshot,&rig,sizeof rig);
    fault.delay_us[0]=UINT32_MAX;
    rejected_bank(B12_INVALID,M11_OK);
    fault.cut[0][0]=fault.cut[0][1]=1;
    rejected_bank(B12_SPLIT,M11_DELIVERY);
    fault.cut[0][0]=fault.cut[0][1]=3;
    rejected_bank(B12_NO_PAIR,M11_DELIVERY);
    fault.conflict[0]=fault.conflict[1]=7;
    rejected_bank(B12_CHECKBACK,M11_DELIVERY);
    fault.power_loss=2;
    input.zone_extra_kw[2]=1050.;
    rejected_bank(B12_FLIGHT,M11_POWER);
    assert(pending.report.destinations==1023u);
    input.zone_extra_kw[2]=0.;
    fault.power_loss=1;
    assert(b12_prepare(&rig,&pending,&input,&fault)==B12_OK);
    assert(!memcmp(snapshot,&rig,sizeof rig));
    advance();
    same_flight(&pending.flight,&rig.flight);
    assert(!pending.terminal&&pending.report.committed&&pending.report.cause==B12_OK);
    assert(pending.fabric.epoch==rig.fabric.epoch&&pending.fabric.commits==rig.fabric.commits);
    assert(pending.fabric.off==1u&&pending.report.accepted==rig.report.accepted);
    assert(pending.report.destinations==rig.report.destinations&&pending.report.frame==rig.report.frame);
    assert(!memcmp(pending.fabric.history,rig.fabric.history,sizeof rig.fabric.history));
    assert(!memcmp(pending.fabric.history_valid,rig.fabric.history_valid,sizeof rig.fabric.history_valid));
    for(unsigned k=0;k<N12_ENDS;k++){
        const M11Receipt *a=pending.fabric.last+k,*b=rig.fabric.last+k;
        assert(a->ballot.observed==b->ballot.observed&&a->ballot.votes==b->ballot.votes);
        assert(a->ballot.selected==b->ballot.selected&&a->ballot.pairs==b->ballot.pairs);
        assert(m11_commands_equal(&a->delivered,&b->delivered));
    }
}

static void equivalence(void)
{
    reset();
    for(unsigned k=0;k<M11_FRAMES;k++){
        assert(m11_step(&direct,&input)==M11_OK);
        b12_defaults(&fault);
        fault.reverse_order=(k%2u)==1u;
        if(k%3u==1u)fault.silence[0]=7;
        if(k%3u==2u)fault.corrupt[1]=7;
        advance();
        same_flight(&rig.flight,&direct);
        assert(rig.report.accepted==(k%3u?30u:60u));
        assert(rig.report.rejected[N12_CRC]==(k%3u==2u?30u:0u));
    }
    printf("Endpoint and direct flight agree on %u frames\n",rig.flight.next);
    input.frame--;
    refused(B12_INVALID);
}

static void paths(void)
{
    reset(); advance();
    fault.replay[0]=7;
    fault.old_epoch[1]=7;
    refused(B12_NO_PAIR);
    assert(rig.report.rejected[N12_FRAME]==30u&&rig.report.rejected[N12_EPOCH]==30u);
    for(unsigned k=0;k<10;k++){
        reset(); advance();
        fault.cut[k][0]=fault.cut[k][1]=1;
        refused(B12_SPLIT);
        assert(rig.report.disagreement&&rig.report.observed[k]==6u);
        reset(); advance();
        fault.cut[k][0]=fault.cut[k][1]=3;
        refused(B12_NO_PAIR);
        assert(rig.report.no_pair==(1u<<k));
        reset(); advance();
        fault.rx_offset_us[k]=300;
        refused(B12_NO_PAIR);
        assert(rig.report.rejected[N12_TIME]==6);
    }
    reset();
    fault.conflict[1]=1;
    advance();
    assert(rig.report.conflict_mask==1&&rig.flight.last.votes==6);
    reset();
    fault.conflict[1]=3;
    refused(B12_NO_PAIR);
    assert(rig.report.conflict_mask==3&&rig.report.no_pair==1023u);
    reset();
    fault.conflict[0]=fault.conflict[1]=7;
    refused(B12_CHECKBACK);
    assert(!rig.report.conflict_mask&&rig.report.destinations==1023u);
    reset();
    fault.repeat[0]=fault.repeat[1]=7;
    advance();
    assert(rig.report.rejected[N12_REPEATED]==60u&&rig.report.accepted==60u);
    reset();
    fault.delay_us[0]=fault.delay_us[1]=201;
    refused(B12_NO_PAIR);
    assert(rig.report.rejected[N12_TIME]==60);
    reset();
    fault.silence[0]=fault.silence[1]=3;
    refused(B12_NO_PAIR);
    reset();
    fault.delay_us[0]=UINT32_MAX;
    refused(B12_INVALID);
}

static void clock_tests(void)
{
    for(unsigned l=0;l<3;l++){
        unsigned bit=1u<<l;
        reset();
        fault.freeze_clock=bit;
        advance();
        assert(!rig.report.stale_grant&&rig.report.permits[0]==7u);
        advance();
        assert(rig.report.window_fault==bit&&rig.report.permits[0]==(7u^bit));
        reset();
        fault.freeze_witness=bit;
        advance(); advance();
        assert(rig.report.fast_fault==bit&&rig.report.permits[0]==(7u^bit));
        reset();
        fault.freeze_clock=fault.freeze_witness=bit;
        advance();
        assert(rig.report.stale_grant==bit&&rig.report.echo_fault==bit);
        advance();
        assert(rig.report.permits[0]==(7u^bit));
        reset();
        fault.freeze_clock=fault.freeze_witness=fault.blind_echo=bit;
        advance(); advance();
        assert(rig.report.repeated_grant==bit&&rig.report.rejected[N12_FRAME]==20);
        assert(rig.flight.last.votes==(7u^bit));
        reset();
        fault.completion[l]=32;
        advance();
        assert(rig.report.fast_fault==bit&&rig.flight.last.votes==(7u^bit));
    }
    reset();
    fault.freeze_clock=fault.freeze_witness=fault.blind_echo=7;
    advance();
    assert(rig.report.stale_grant==7);
    refused(B12_NO_PAIR);
    assert(rig.report.rejected[N12_FRAME]==60);
    reset();
    fault.false_echo=1;
    advance();
    assert(rig.report.uncommanded==1&&rig.report.echo_fault==1&&rig.flight.last.votes==6);
}

/* Dropping a status read at the end of a conversion must never cause
 * its data to be attached to a new trigger time or latch a healthy IMU. */
static void auxiliary_recovery(void)
{
    for(unsigned phase=0;phase<4;phase++){
        reset();
        for(unsigned k=0;k<100u+phase;k++)advance();
        O10State *s=rig.flight.sensors+1;
        unsigned before=s->samples[O10_BARO];
        input.sensor_fault[1]=O10_I2C_IO;
        for(unsigned k=0;k<8u;k++){
            advance();
            assert(!s->latched&&s->available&&s->samples[O10_BARO]==before);
            if(k>=3u)assert(!s->bmp.busy);
        }
        input.sensor_fault[1]=O10_NORMAL;
        for(unsigned k=0;k<40u;k++)advance();
        assert(!s->latched&&s->available&&s->samples[O10_BARO]>before);
        assert(rig.flight.last.votes==7);
    }
}

static void sensors(void)
{
    reset();
    for(unsigned k=0;k<100;k++)advance();
    input.sensor_fault[1]=O10_I2C_IO;
    advance();
    O10State *s=rig.flight.sensors+1;
    assert(s->status[O10_IMU]==S_OK&&s->status[O10_GNSS]==S_OK);
    assert(s->status[O10_BARO]==S_IO&&s->status[O10_MAG]==S_IO&&s->status[O10_DP]==S_IO);
    assert(rig.flight.last.pressure_ok==5);
    reset();
    fault.power_loss=2;
    advance();
    assert(rig.flight.last.votes==5&&rig.flight.sensors[1].next==0);
    b12_defaults(&fault);
    advance();
    assert(rig.flight.last.votes==5&&rig.fabric.off==2);
    fault.power_loss=1;
    refused(B12_FLIGHT);
    assert(rig.report.control==M11_SENSORS);
    reset();
    input.sensor_fault[0]=O10_IMU_IO;
    advance();
    assert(rig.flight.last.votes==6);
    input.sensor_fault[0]=O10_NORMAL;
    for(unsigned j=0;j<19;j++){advance();assert(rig.flight.last.votes==6);}
    advance();
    assert(rig.flight.last.votes==7);
}

static void queued_delivery(void)
{
    for(unsigned dest=0;dest<N12_ENDS;dest++)for(unsigned src=0;src<N12_LANES;src++){
        reset();
        /* Add 100 us to a 100 us path. Exactly 200 us still qualifies. */
        fault.queued_us[dest][0][src]=100u;
        advance();
        assert(rig.report.accepted==60u&&rig.flight.last.votes==7u);
        fault.queued_us[dest][0][src]++;
        advance();
        assert(rig.report.accepted==59u&&rig.report.rejected[N12_TIME]==1u);
        assert(rig.flight.last.votes==7u); /* B still delivers this source */
        fault.queued_us[dest][1][src]=1u;
        refused(B12_SPLIT);
        assert(rig.report.rejected[N12_TIME]==2u&&rig.report.destinations==1023u);
        assert(rig.report.observed[dest]==(7u^(1u<<src)));
        /* The first valid endpoint is the comparison basis, not a diagnosis. */
        assert(rig.report.disagreement==(dest?(1u<<dest):1022u));
    }
    reset();
    fault.queued_us[9][0][0]=fault.queued_us[9][1][0]=UINT16_MAX;
    fault.queued_us[9][0][1]=fault.queued_us[9][1][1]=UINT16_MAX;
    refused(B12_NO_PAIR);
    assert(rig.report.no_pair==512u&&rig.report.rejected[N12_TIME]==4u);
}

static void separate_buses(void)
{
    const unsigned faults[]={O12_BARO_IO,O12_MAG_IO,O12_DP_IO};
    const unsigned device[]={O10_BARO,O10_MAG,O10_DP};
    for(unsigned i=0;i<3;i++){
        reset();
        for(unsigned k=0;k<100u;k++)advance();
        input.sensor_fault[1]=faults[i];
        O10State *s=rig.flight.sensors+1;
        uint32_t prior[O10_DEVICES];
        memcpy(prior,s->samples,sizeof prior);
        for(unsigned k=0;k<40u;k++)advance();
        for(unsigned d=0;d<O10_DEVICES;d++){
            if(d==device[i])assert(s->samples[d]==prior[d]&&s->errors[d]);
            else assert(s->samples[d]>prior[d]&&!s->errors[d]);
        }
        assert(s->available&&!s->latched);
        assert(rig.flight.last.pressure_ok==(i==2u?5u:7u));
        assert(!rig.flight.aborted);
    }
}

int main(void)
{
    invalid_banks();
    adjacent_banks();
    prepare_mission();
    prepare_bench();
    paths();
    clock_tests();
    sensors();
    auxiliary_recovery();
    separate_buses();
    queued_delivery();
    equivalence();
    puts("All ten endpoint subsets, timing, freeze, re-entry and refusal checks passed");
    return 0;
}
