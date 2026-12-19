/* SPDX-License-Identifier: GPL-3.0-or-later
 * Exhaustive logical availability experiment. Sources are lost together
 * for 25 consecutive frames after a common checkpoint. Numeric corruption,
 * hardware independence, and continued flight are outside this predicate. */
#include "triplex10.h"
#include "mission11.h"
#include <stdio.h>
#include <string.h>

static T10Run start,trial;
static M11Run flight,clone;
enum { DURATION=25 };

static unsigned hover_step(T10Run *s,unsigned k,unsigned mask)
{
    T10Input in={.frame=k,.backup_faults=(mask>>3)&3u};
    for(unsigned i=0;i<3;i++)if(mask&(1u<<i))in.sensor_fault[i]=O10_IMU_IO;
    V11Pair m=v11_instruments(k,s->plant.body.p[2],s->plant.body.v[2]);
    if(mask&32u)m.local_down_m.valid=false;
    if(mask&64u)m.doppler_down_mps.valid=false;
    return t11_step(s,&in,&m);
}
static bool hover(bool standby,bool allow)
{
    if(!t10_init(&start))return false;
    if(allow)v11_outage_trial_reset(&start.vertical);
    for(unsigned i=0;i<240;i++){
        unsigned mask=standby&&i==200u?3u:0u;
        if(hover_step(&start,i,mask)!=T10_OK)return false;
    }
    if(start.backup_latched!=standby)return false;
    for(unsigned mask=0;mask<128;mask++){
        trial=start;
        unsigned status=0,n=0;
        for(;n<DURATION;n++){
            status=hover_step(&trial,240u+n,mask);
            if(status)break;
        }
        printf("%s,%s,240,%u,%u,%u,%u,%u\n",allow?"single":"strict",standby?"backup":"hover",mask,n,
               status,trial.last.vertical_fault,trial.last.authority);
    }
    return true;
}

static bool conversion(bool allow)
{
    M11Input in={.substeps=2,.cruise_mps=62.};
    f11_defaults(&in.world);
    if(!m11_init(&flight,&in.world))return false;
    if(allow)v11_outage_trial_reset(&flight.vertical);
    const unsigned checkpoints[]={1200,8400,12000,15100,24500};
    for(unsigned j=0;j<sizeof checkpoints/sizeof checkpoints[0];j++){
        unsigned onset=checkpoints[j];
        while(flight.next<onset){
            in.frame=flight.next;
            if(m11_step(&flight,&in))return false;
        }
        for(unsigned mask=0;mask<128;mask++){
            if(mask&24u)continue; /* No two hot standby laws in this graph. */
            clone=flight;
            unsigned status=0,n=0;
            for(;n<DURATION;n++){
                M11Input u=in;
                u.frame=onset+n;
                u.witness_outage=(mask>>5)&3u;
                for(unsigned i=0;i<3;i++)if(mask&(1u<<i))u.sensor_fault[i]=O10_IMU_IO;
                status=m11_step(&clone,&u);
                if(status)break;
            }
            printf("%s,tilt,%u,%u,%u,%u,%u,%u\n",allow?"single":"strict",onset,mask,n,status,clone.last.detail,clone.last.votes);
        }
    }
    return true;
}
int main(void)
{
    puts("policy,graph,onset,mask,accepted,status,detail,votes");
    for(unsigned i=0;i<2;i++)
        if(!hover(false,i!=0)||!hover(true,i!=0)||!conversion(i!=0))return 3;
    return fflush(stdout)==0?0:4;
}
