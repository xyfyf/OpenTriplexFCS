/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "mission11.h"
#include "triplex10.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Test assertions required
#endif
static void invalid_paths(void)
{
    for(unsigned missing=1;missing<=2;missing++){
        for(unsigned test=0;test<9;test++){
            V11State x;
            v11_outage_trial_reset(&x);
            for(unsigned k=0;k<200;k++){
                V11Pair pair=v11_instruments(k,0.,0.);
                V11Sample *gone=missing==1?&pair.local_down_m:&pair.doppler_down_mps;
                V11Sample *live=missing==2?&pair.local_down_m:&pair.doppler_down_mps;
                if(test==0||k==10)gone->valid=false;
                if(k>=10)gone->value=NAN; /* optional returning source stays quarantined */
                unsigned expected=0;
                if(test==0)expected=V11_SOURCE;
                if(k==20)switch(test){
                case 1:live->valid=false;expected=V11_SOURCE;break;
                case 2:live->time_us-=1501;expected=V11_AGE;break;
                case 3:live->frame--;expected=V11_SEQUENCE;break;
                case 4:live->domain=gone->domain;expected=V11_SOURCE;break;
                case 5:live->value=NAN;expected=V11_DATA;break;
                default:break;
                }
                assert(v11_observe(&x,k,&pair)==expected);
                if(expected)break;
                assert(x.lost==(k>=10?missing:0u));
                double down[4]={0},speed[3]={0};
                if(test==6&&k==20)down[0]=down[1]=1.;
                unsigned mask=test==7&&k==20?1u:7u;
                unsigned status=v11_compare(&x,down,speed,mask);
                if((test==6||test==7)&&k==20){
                    assert(status==V11_UNOBSERVABLE);break;
                }
                assert(!status&&v11_motion(&x,speed,7)==V11_OK);
            }
        }
    }
}
static void hover(void)
{
    static T10Run s;
    for(unsigned mask=1;mask<=2;mask++){
        assert(t10_init(&s));
        v11_outage_trial_reset(&s.vertical);
        for(unsigned k=0;k<3000;k++){
            T10Input u={.frame=k};
            V11Pair w=v11_instruments(k,s.plant.body.p[2],s.plant.body.v[2]);
            if(k>=200&&k<800){
                w.local_down_m.valid=mask!=1;
                w.doppler_down_mps.valid=mask!=2;
            }
            if(k>350)u.request.p[2]=k<1400?-.8:.2;
            if(k==2999){
                u.extra_down_bias[0]=u.extra_down_bias[1]=1.;
                assert(t11_step(&s,&u,&w)==T11_VERTICAL);
                assert(s.last.vertical_fault==V11_UNOBSERVABLE);
                break;
            }
            assert(t11_step(&s,&u,&w)==T10_OK&&!s.conditioned);
            assert(s.vertical.lost==(k<200?0u:mask));
        }
    }
}
static void remaining_trajectory(void)
{
    static M11Run base,s;
    M11Input in={.substeps=2,.cruise_mps=62.,.turn_rad=.38};
    f11_defaults(&in.world);
    assert(m11_init(&base,&in.world));
    v11_outage_trial_reset(&base.vertical);
    unsigned trials=0;
    const unsigned onset[]={1200,8400,12000,15100,24500};
    for(unsigned k=0;k<5;k++){
        while(base.next<onset[k]){
            in.frame=base.next;
            assert(m11_step(&base,&in)==M11_OK);
        }
        for(unsigned mask=1;mask<3;mask++)for(unsigned restore=0;restore<2;restore++){
            s=base;
            while(s.next<M11_FRAMES){
                M11Input u=in;
                u.frame=s.next;
                if(!restore||s.next<onset[k]+31u)u.witness_outage=mask;
                assert(m11_step(&s,&u)==M11_OK);
                assert(s.vertical.lost==mask&&s.last.shared_down==0);
                assert(s.last.votes==7u&&!s.aborted&&fabs(s.last.cross_track)<.3);
            }
            assert(s.last.phase==M11_FINAL&&fabs(s.plant.body.p[2]+2.)<.15);
            trials++;
        }
    }
    assert(trials==20);
}
int main(void)
{
    invalid_paths();
    hover();
    remaining_trajectory();
    puts("PASS strict rejection of malformed surviving paths and 20 full remaining mission runs.");
    return 0;
}
