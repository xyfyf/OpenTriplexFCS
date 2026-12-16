/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "triplex10.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Test assertions required
#endif

static void contracts(void)
{
    for(unsigned k=0;k<12;k++){
        V11State x;
        v11_reset(&x);
        V11Pair pair=v11_instruments(0,0.,0.);
        assert(v11_observe(&x,0,&pair)==V11_OK);
        pair=v11_instruments(1,0.,0.);
        unsigned expected=V11_OK;
        switch(k){
        case 0:pair.local_down_m.time_us-=1500;break;
        case 1:pair.local_down_m.time_us-=1501;expected=V11_AGE;break;
        case 2:pair.doppler_down_mps.time_us++;expected=V11_AGE;break;
        case 3:pair.local_down_m.frame=0;expected=V11_SEQUENCE;break;
        case 4:pair.local_down_m.value=NAN;expected=V11_DATA;break;
        case 5:pair.doppler_down_mps.value=INFINITY;expected=V11_DATA;break;
        case 6:pair.doppler_down_mps.valid=false;expected=V11_SOURCE;break;
        case 7:pair.local_down_m.value=.085;break;
        case 8:pair.local_down_m.value=nextafter(.085,1.);expected=V11_DISAGREE;break;
        case 9:pair.doppler_down_mps.value=.3;expected=V11_DATA;break;
        case 10:pair.doppler_down_mps.domain=1;expected=V11_SOURCE;break;
        default:pair.local_down_m.time_us=0;expected=V11_AGE;break;
        }
        assert(v11_observe(&x,1,&pair)==expected);
        if(expected){
            pair=v11_instruments(1,0.,0.);
            assert(v11_observe(&x,1,&pair)==expected&&x.next==1u);
        }
    }
    V11State x;
    v11_reset(&x);
    for(unsigned f=0;f<=V11_MAX_FRAMES;f++){
        double t=(double)f*.005;
        V11Pair pair=v11_instruments(f,sin(t),cos(t));
        unsigned reason=v11_observe(&x,f,&pair);
        assert(reason==(f==V11_MAX_FRAMES?V11_EXPIRED:V11_OK));
        if(!reason){
            const double p[]={sin(t),sin(t),sin(t),sin(t)};
            const double v[]={cos(t),cos(t),cos(t)};
            assert(!v11_compare(&x,p,v,15u)&&!x.latched);
        }
    }
    assert(v11_observe(NULL,0,NULL)==V11_DATA);
    v11_reset(&x);
    assert(v11_observe(&x,0,NULL)==V11_DATA);
}
static void thresholds(void)
{
    V11State x;
    v11_reset(&x);
    for(unsigned f=0;f<30;f++){
        V11Pair pair=v11_instruments(f,0.,0.);
        double z[4]={.06,f<15u?.061:0.,f==12u?.151:0.,0.};
        double v[3]={0.,f>=10u?.052:0.,f>=10u?.052:0.};
        assert(!v11_observe(&x,f,&pair));
        assert(v11_compare(&x,z,v,15)==(f==29u?V11_RATE:V11_OK));
        if(f<9)assert(!x.latched);
        if(f==9)assert(x.latched==2u);
        if(f==12)assert(x.latched==6u);
        if(f==28)assert(!x.divergent&&x.latched==6u);
    }
    v11_reset(&x);
    V11Pair p=v11_instruments(0,0.,0.);
    assert(!v11_observe(&x,0,&p));
    const double zero[4]={0};
    assert(!v11_compare(&x,zero,zero,15));
    assert(v11_compare(&x,zero,zero,15)==V11_SEQUENCE);
}
static void motion_consistency(void)
{
    V11State s;
    v11_reset(&s);
    const double down[4]={0};
    for(unsigned k=0;k<500;k++){
        V11Pair w=v11_instruments(k,0.,0.);
        double zero[3]={0};
        double a[3]={0.,0.,15.};
        if(k>=200)a[0]=a[1]=.2;
        assert(!v11_observe(&s,k,&w)&&!v11_compare(&s,down,zero,15));
        unsigned z=v11_motion(&s,a,k==150?1u:7u);
        if(k==150)assert(!s.primed);
        if(z){
            assert(k>=260&&k<270&&z==V11_INERTIAL);
            return;
        }
    }
    assert(0);
}
static T10Run rig;
static void guarded(void)
{
    unsigned combinations=0;
    for(unsigned mask=3;mask<=6;mask++)if(mask!=4){
        for(unsigned fault=0;fault<=3;fault++){
            assert(t10_init(&rig));
            for(unsigned f=0;f<1000;f++){
                T10Input in={.frame=f};
                V11Pair pair=v11_instruments(f,rig.plant.body.p[2],rig.plant.body.v[2]);
                if(f>=200){
                    in.backup_faults=fault;
                    if(f<600){
                        in.position_bias_mask=mask;
                        in.height_check_bias=1.;
                    }
                }
                assert(!t11_step(&rig,&in,&pair));
                assert(fabs(rig.plant.body.p[2])<.03);
                if(f<200){assert(!rig.last.suspect_down);continue;}
                assert(rig.last.suspect_down==(mask|8u));
                if(!fault)assert(rig.last.authority==24u&&!rig.last.conditioned_down);
                else assert(rig.last.authority==7u&&rig.last.conditioned_down==7u&&
                            !strcmp(a10_status(&rig.last).action,"SHARED_HEIGHT"));
            }
            combinations++;
        }
    }
    assert(combinations==12);
    for(unsigned n=0;n<6;n++){
        assert(t10_init(&rig));
        T10Input u={0};
        V11Pair pair=v11_instruments(0,0.,0.);
        assert(!t11_step(&rig,&u,&pair));
        u.frame=1;
        pair=v11_instruments(1,0.,0.);
        if(n==0)pair.local_down_m.valid=false;
        if(n==1)u.position_bias_mask=7u,u.height_check_bias=1.,u.backup_faults=3;
        if(n==2)u.position_bias_mask=3u,u.backup_faults=3,u.extra_rate_bias[2]=.2;
        if(n==3)pair.doppler_down_mps.time_us=10u;
        T10Plant before=rig.plant;
        E10State sink=rig.sink;
        assert((n==4?t10_step(&rig,&u):t11_step(&rig,&u,n==5?NULL:&pair))==T11_VERTICAL);
        assert(rig.last.vertical_fault&&rig.sink.committed==1u);
        assert(t11_step(&rig,&u,&pair)==T11_VERTICAL);
        assert(!memcmp(&sink,&rig.sink,sizeof sink));
        assert(!memcmp(&before,&rig.plant,sizeof before));
    }
}
int main(void)
{
    contracts();
    thresholds();
    motion_consistency();
    guarded();
    puts("PASS vertical monitor: age, source, motion, drift, latching, rollback and recovery.");
    return 0;
}
