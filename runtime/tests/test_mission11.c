/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "mission11.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Test assertions required
#endif
static M11Run live,before;
static M11Input trial(void)
{
    M11Input in={.substeps=2,.cruise_mps=62.};
    f11_defaults(&in.world);
    assert(m11_init(&live,&in.world));
    return in;
}
static void rejected(M11Input *in,unsigned status)
{
    memcpy(&before,&live,sizeof live);
    assert(m11_step(&live,in)==status&&live.terminal==status);
    M11Record first=live.last;
    assert(m11_step(&live,NULL)==status);
    assert(live.last.frame==first.frame&&live.last.status==first.status);
    assert(live.next==before.next&&live.energy_kwh==before.energy_kwh);
    assert(!memcmp(&live.plant,&before.plant,sizeof live.plant));
    assert(!memcmp(&live.sensors,&before.sensors,sizeof live.sensors));
    assert(!memcmp(&live.guard,&before.guard,sizeof live.guard));
    assert(!memcmp(&live.law,&before.law,sizeof live.law));
    assert(!memcmp(&live.vertical,&before.vertical,sizeof live.vertical));
    assert(!memcmp(&live.last_command,&before.last_command,sizeof live.last_command));
}
static void rejection_matrix(void)
{
    for(unsigned n=0;n<15;n++){
        M11Input in=trial();
        for(unsigned j=0;j<10;j++){
            in.frame=j;
            assert(m11_step(&live,&in)==M11_OK);
        }
        in.frame=10;
        unsigned status=M11_INPUT;
        switch(n){
        case 0:in.frame=9;status=M11_SEQUENCE;break;
        case 1:in.world.lift_scale=NAN;break;
        case 2:in.world.cg[1]=INFINITY;break;
        case 3:in.substeps=0;break;
        case 4:in.command_fault=8;break;
        case 5:in.air_reference_error[0]=NAN;break;
        case 6:in.height_offset[0]=NAN;break;
        case 7:in.blocked_refs=3;status=M11_AIRDATA;break;
        case 8:in.command_fault=5;status=M11_CONTROL;break;
        case 9:in.zone_extra_kw[2]=1050.;status=M11_POWER;break;
        case 10:in.sensor_fault[0]=in.sensor_fault[1]=O10_IMU_IO;status=M11_SENSORS;break;
        case 11:in.tracker_bias_m=.1;status=M11_VERTICAL;break;
        case 12:in.doppler_bias_mps=.4;status=M11_VERTICAL;break;
        case 13:live.energy_kwh=65.;status=M11_ENERGY;break;
        case 14:in.cruise_mps=35.;break;
        }
        rejected(&in,status);
    }
}
static void boundaries(void)
{
    F11Target r={0},previous={0};
    unsigned phase=0u,mask=0u;
    for(unsigned k=0;k<M11_FRAMES;k++){
        assert(m11_reference(k,62.,&r,&phase));
        assert(fabs(r.speed-previous.speed)<=.01&&fabs(r.altitude-previous.altitude)<=.01);
        assert(phase<=M11_FINAL);
        mask|=1u<<phase;
        previous=r;
    }
    assert(mask==511u&&r.speed==0.&&r.altitude==2.);
    assert(!m11_reference(M11_FRAMES,62.,&r,&phase));
    assert(!m11_reference(0,NAN,&r,&phase));
    assert(!m11_reference(0,62.,NULL,&phase));
}
static void instruments(void)
{
    M11Input in=trial();
    double north=0.,max_jump=0.,support=0.;
    for(unsigned j=0;j<M11_FRAMES;j++){
        in.frame=j;
        assert(m11_step(&live,&in)==M11_OK);
        assert(live.next==j+1u&&live.last.votes==7u&&live.last.selected<3);
        assert(live.last.air_flags==0&&!live.last.limited);
        assert(live.vertical.next==live.next&&live.guard.next==live.next);
        double estimated=live.local_n[0]+(double)live.sensors[0].nav.p[0];
        max_jump=fmax(max_jump,fabs(estimated-north));
        north=estimated;
        assert(fabs(estimated-live.plant.body.p[0])<.5);
        if(live.last.phase==M11_CRUISE){
            assert(live.last.tilt_min>1.56);
            support=fmax(support,live.last.measured_support);
        }
    }
    assert(max_jump<.34&&live.local_n[0]==2000.&&support>.96);
    for(unsigned j=0;j<3;j++){
        const O10State *a=live.sensors+j;
        assert(a->samples[O10_IMU]==M11_FRAMES&&a->samples[O10_DP]==M11_FRAMES/4u);
        assert(a->samples[O10_GNSS]==M11_FRAMES/20u&&a->nav.accepted[2]==M11_FRAMES/20u);
        assert(a->samples[O10_MAG]==M11_FRAMES/5u&&a->samples[O10_BARO]==M11_FRAMES/4u);
    }
    assert(fabs(live.plant.body.p[2]+2.)<.1);
    printf("Mission bytes=%zu, final N=%.5f, largest estimator step=%.6f m\n",
           sizeof live,north,max_jump);
}
static void monotone_abort(void)
{
    M11Input in=trial();
    double previous=0.;
    unsigned switches=0,selected=0;
    for(unsigned k=0;k<15000;k++){
        in.frame=k;
        if(k>=7600){
            double drift=fmin(18.,.009*(double)(k-7600u));
            for(unsigned i=0;i<3;i++)in.pitot_offset[i]=drift;
            in.air_reference_error[0]=-drift;
        }
        assert(m11_step(&live,&in)==M11_OK);
        const M11Record *r=&live.last;
        if(live.aborted){
            assert(r->phase==M11_ABORT&&r->action.tilt_ref<=previous);
            for(unsigned i=0;i<6;i++)assert(r->action.command.tilt[i]<=previous);
            if(selected!=r->selected)switches++;
        }
        selected=r->selected;
        previous=r->action.tilt_ref;
    }
    assert(live.aborted&&switches>0&&live.abort_frame<9000u);
}
int main(void)
{
    boundaries();
    rejection_matrix();
    instruments();
    monotone_abort();
    puts("PASS three sensor chains, 15 rejection paths and local coordinate continuity.");
    return 0;
}
