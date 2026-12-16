/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "bench12.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static B12Run rig;
static M11Run direct;
static M11Input input;
static B12Faults fault;

static void reset(void)
{
    input=(M11Input){.substeps=2,.cruise_mps=62.};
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
        const M11Run *a=&rig.flight;
        assert(a->last.selected==direct.last.selected&&a->last.votes==direct.last.votes);
        assert(m11_commands_equal(&a->last_command,&direct.last_command));
        assert(m11_commands_equal(&a->plant.actual,&direct.plant.actual));
        assert(!memcmp(a->plant.body.p,direct.plant.body.p,sizeof direct.plant.body.p));
        assert(!memcmp(a->plant.body.q,direct.plant.body.q,sizeof direct.plant.body.q));
        assert(!memcmp(a->plant.body.v,direct.plant.body.v,sizeof direct.plant.body.v));
        assert(!memcmp(a->plant.body.omega,direct.plant.body.omega,sizeof direct.plant.body.omega));
        assert(a->energy_kwh==direct.energy_kwh);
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
