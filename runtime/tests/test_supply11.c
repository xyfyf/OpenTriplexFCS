/* SPDX-License-Identifier: GPL-3.0-or-later
 * Independent rational targets from tools/common_power11.py. */
#include "mission11.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Test assertions required
#endif
static void compare_static(void)
{
    const double xy[5][2]={{0.,0.},{.12,0.},{-.12,0.},{0.,.10},{0.,-.10}};
    const double base[5][4]={
        {614250./29.,28000.,21000.,21000.},
        {83790000./4303.,28000.,21000.,1725000./89.},
        {12180000./527.,1102500./41.,21000.,12075000./527.},
        {245700./11.,28000.,21000.,2415000./121.},
        {1186500./59.,28000.,21000.,2415000./109.}
    };
    F11Hover h;
    for(unsigned layout=0;layout<2;layout++)for(unsigned i=0;i<5;i++)for(unsigned j=0;j<4;j++){
        double optimum=layout?(i==2?1102500./41.:28000.):base[i][j];
        double limit=7000.*2400.*F11_G/optimum;
        assert(f11_supply_hover(2400.,xy[i][0],xy[i][1],layout,1u<<j,7000.,&h));
        assert(fabs(h.cap_required-limit)<1.e-7&&fabs(h.lower_bound-limit)<1.e-7);
        assert(h.attainable==(limit<=7000.));
        double sum=0.;
        for(unsigned k=0;k<6;k++){
            sum+=h.thrust[k];
            assert(h.thrust[k]>=0.&&h.thrust[k]<=limit*f11_cap(layout,1u<<j,k)/7000.+1.e-6);
        }
        assert(fabs(sum-2400.*F11_G)<1.e-6);
        assert(f11_supply_hover(2400.,xy[i][0],xy[i][1],layout,1u<<j,limit-1.e-4,&h));
        assert(!h.attainable);
    }
    assert(!f11_supply_hover(2400.,0.,0.,0,3,7000.,&h));
    assert(!f11_supply_hover(2400.,0.,0.,2,0,7000.,&h));
    assert(!f11_supply_hover(2400.,0.,0.,0,0,NAN,&h));
    assert(!f11_supply_hover(2400.,0.,0.,0,0,7000.,NULL));
}
static void threshold(void)
{
    F11Hover h;
    /* Exact limiting certificates in tools/authority11.py. */
    const double critical=1316893./3500000.;
    for(unsigned zone=1;zone<=3;zone+=2){
        for(int k=-1;k<=1;k++){
            const double fraction=critical+(double)k*1.e-6;
            assert(f11_supply_hover_at(2400.,.12,0.,1,1u<<zone,7000.,fraction,&h));
            assert(h.attainable==(k>=0));
            if(!k)assert(fabs(h.cap_required-7000.)<1.e-6);
        }
    }
    assert(!f11_supply_hover_at(2400.,0.,0.,1,1,7000.,.19,&h));
    assert(!f11_supply_hover_at(2400.,0.,0.,1,1,7000.,NAN,&h));
    assert(isnan(f11_cap_at(0,1,0,NAN))&&isnan(f11_cap_at(0,1,0,1.1)));
    assert(f11_cap_at(0,1,0,.4)==2800.&&f11_cap_at(0,3,0,.4)==0.);
    assert(f11_cap_at(0,0,0,.4)==7000.);
}
static void distribute(void)
{
    double kw[4]={0},tilt[6]={0},thrust[6]={0};
    for(unsigned layout=0;layout<2;layout++){
        unsigned count[4]={0};
        for(unsigned j=0;j<6;j++){
            unsigned x=f11_feed_id(layout,j,0),y=f11_feed_id(layout,j,1);
            assert(x<y&&y<4);
            count[x]++;count[y]++;
        }
        for(unsigned j=0;j<4;j++)assert(count[j]==3u);
        for(unsigned mask=0;mask<16;mask++){
            double sum=0.,expected=0.;
            for(unsigned j=0;j<6;j++){
                unsigned n=0;
                for(unsigned a=0;a<2;a++)if(!(mask&(1u<<f11_feed_id(layout,j,a))))n++;
                double cap=f11_cap(layout,mask,j);
                assert(cap==(double)n*3500.);
                thrust[j]=cap*.5;
                tilt[j]=.1*(double)j;
                expected+=200.*pow(thrust[j]/4000.,1.5)+thrust[j]*44.*sin(tilt[j])/830.;
            }
            assert(f11_zone_power(layout,mask,thrust,tilt,44.,kw));
            for(unsigned j=0;j<4;j++){
                assert((kw[j]==0.)==((mask&(1u<<j))!=0));
                sum+=kw[j];
            }
            assert(fabs(sum-expected)<1.e-9);
        }
    }
    assert(f11_feed_id(0,6,1)==4&&f11_feed_id(2,1,0)==4&&f11_feed_id(0,3,2)==4);
    assert(isnan(f11_cap(0,16,5))&&isnan(f11_cap(2,1,0))&&isnan(f11_cap(0,0,6)));
    kw[0]=123.;
    thrust[0]=1.;
    assert(!f11_zone_power(0,3,thrust,tilt,44.,kw)&&kw[0]==123.);
    assert(!f11_zone_power(0,1,thrust,tilt,-1.,kw));
    assert(!f11_zone_power(0,1,thrust,NULL,12.,kw));
    assert(!f11_zone_power(1,0,thrust,tilt,12.,NULL));
    tilt[5]=NAN;
    assert(!f11_zone_power(0,1,thrust,tilt,44.,kw)&&kw[0]==123.);
}
static void readback(void)
{
    static M11Run m;
    for(unsigned layout=0;layout<2;layout++)for(unsigned zone=0;zone<4;zone++){
        M11Input in={.substeps=2,.cruise_mps=62.};
        f11_defaults(&in.world);
        in.world.layout=layout;
        assert(m11_init(&m,&in.world));
        for(unsigned k=0;k<=20;k++){
            in.frame=k;
            if(k==9){
                in.world.supply_fault=1u<<zone;
                in.voltage_fault=1u<<zone;
            }
            if(k==20){
                unsigned code=m11_step(&m,&in);
                /* Samples at 12,16,20. First assertion must not precede the third. */
                assert(m.last.supply_lost==(1u<<zone));
                if(code==M11_NO_EXIT){
                    assert(!layout&&zone!=1&&m.supply_lost==0&&m.next==20);
                }else{
                    assert(code==M11_OK&&m.last.zone_kw[zone]==0.);
                    assert(m.supply_lost==(1u<<zone));
                }
            }else{
                assert(m11_step(&m,&in)==M11_OK);
                assert(!m.supply_lost);
            }
        }
    }
    M11Input in={.substeps=2,.cruise_mps=62.};
    f11_defaults(&in.world);
    assert(m11_init(&m,&in.world));
    in.world.supply_fault=15;
    assert(m11_step(&m,&in)==M11_NO_EXIT&&m.last.supply_lost==15&&m.next==0);
    for(unsigned n=0;n<5;n++){
        f11_defaults(&in.world);
        in.voltage_fault=in.current_fault=0;
        assert(m11_init(&m,&in.world));
        switch(n){
        case 0:in.world.layout=1;break;
        case 1:in.world.supply_fault=16;break;
        case 2:in.voltage_fault=16;break;
        case 3:in.current_fault=16;break;
        default:in.world.layout=2;break;
        }
        assert(m11_step(&m,&in)==M11_INPUT&&m.next==0);
    }
}
int main(void)
{
    compare_static();
    threshold();
    distribute();
    readback();
    puts("PASS 40 static LP comparisons, 32 feed masks, 8 delayed feedback paths.");
    return 0;
}
