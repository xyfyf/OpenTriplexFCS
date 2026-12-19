#include "consensus.h"
/* Offline comparison only. All positions are down-positive relative to the same
   origin. A second, synthetic barometric channel does not confer independence. */
uint32_t t9_height_gate(const State8 *s,Snapshot8 ports[3],uint32_t stamp,double down_m)
{
    if(!s||!ports)return 7u;
    uint32_t rejected=0;
    for(unsigned j=0;j<3;j++){
        if(!ports[j].valid)continue;
        uint32_t age=ports[j].stamp_us-stamp;
        double expected=down_m+ports[j].vel[2]*(double)age*1.e-6;
        if(ports[j].seq!=s->next||ports[j].now_us-stamp>20000u||age>20000u||!inside8(down_m,-100.,100.)||
           !inside8(ports[j].xyz[2]-expected,-.4,.4)){
            ports[j].valid=0;
            rejected|=1u<<j;
        }
    }
    return rejected;
}
/* Compare three pressure-derived local heights, sharing one synthetic time.
   Require a close pair, then gate on the median. This is a separate experiment. */
uint32_t t9_pressure_gate(const State8 *s,Snapshot8 in[3],uint32_t stamp,const double z[3])
{
    if(!s||!in||!z) return 7u;
    double h[3]={};
    unsigned n=0;
    for(unsigned j=0;j<3;j++) if(inside8(z[j],-100.,100.)){
        unsigned k=n;
        while(k>0 && h[k-1]>z[j]){ h[k]=h[k-1]; k--; }
        h[k]=z[j]; n++;
    }
    double ref=101.;
    if(n==2 && h[1]-h[0]<=.3)ref=(h[0]+h[1])*.5;
    if(n==3 && (h[1]-h[0]<=.3 || h[2]-h[1]<=.3)) ref=h[1];
    return t9_height_gate(s,in,stamp,ref);
}
