/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic topology and a configurable winding derating hypothesis.
 * A power proxy cannot establish electrical, thermal or structural limits. */
#include "tilt_internal.h"

static const unsigned pair[2][6][2]={
    {{0,1},{0,2},{0,3},{2,3},{1,3},{1,2}},
    {{0,1},{2,3},{0,3},{0,3},{1,2},{1,2}}
};
unsigned f11_feed_id(unsigned layout,unsigned station,unsigned winding)
{
    return layout<2&&station<6&&winding<2?pair[layout][station][winding]:4u;
}
double f11_cap(unsigned layout,unsigned lost,unsigned station)
{
    return f11_cap_at(layout,lost,station,.5);
}
double f11_cap_at(unsigned layout,unsigned lost,unsigned station,double retained)
{
    if(layout>1u||lost>15u||station>5u||!valid(retained,0.,1.))return NAN;
    unsigned live=0;
    for(unsigned k=0;k<2;k++)if(!(lost&(1u<<pair[layout][station][k])))live++;
    return live==2u?7000.:live==1u?7000.*retained:0.;
}
bool f11_zone_power(unsigned layout,unsigned lost,const double thrust[6],const double angle[6],
                    double air_mps,double kw[4])
{
    if(layout>1u||lost>15u||!kw||!thrust||!angle||!valid(air_mps,0.,120.))return false;
    double total[4]={0};
    for(unsigned j=0;j<6;j++){
        if(!valid(thrust[j],0.,7000.)||!valid(angle[j],0.,F11_HALF_PI))return false;
        unsigned count=0;
        for(unsigned k=0;k<2;k++)if(!(lost&(1u<<pair[layout][j][k])))count++;
        if(!count){
            if(thrust[j]>0.)return false;
            continue;
        }
        double ratio=thrust[j]/4000.;
        double work=thrust[j]*air_mps*rm11_sin(angle[j])/(1000.*.83);
        double share=(200.*ratio*sqrt(ratio)+work)/(double)count;
        for(unsigned k=0;k<2;k++){
            unsigned zone=pair[layout][j][k];
            if(!(lost&(1u<<zone)))total[zone]+=share;
        }
    }
    for(unsigned j=0;j<4;j++)kw[j]=total[j];
    return true;
}
