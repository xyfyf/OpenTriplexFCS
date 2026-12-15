#include "frame.h"
/* Separate reconstruction. Does not call the bound builder or solver. */
bool check8(const State8 *s,const Snapshot8 *i,Report8 *r)
{
    if(i->seq!=r->seq||i->epoch!=r->epoch||i->isolated!=r->isolated) return false;
    const double *t=r->proposal;
    for(unsigned j=0;j<6;j++){
        if(!inside8(t[j],0,i->cap[j])) return false;
        if(i->isolated&(1u<<j)){
            if(t[j]!=0) return false;
        }else if(!inside8(t[j]-s->prior[j],-1200.00000001,1200.00000001)) return false;
    }
    double f=t[0]+t[1]+t[3]+t[4],h=t[2]+t[5],sum=f+h;
    double actual[4]={sum,
        4*(t[0]-t[3])+1.7*(t[1]-t[4])+1.1*(t[2]-t[5])+s->y*sum,
        .7*f-1.4*h-s->x*sum,.08*((t[0]+t[2]+t[4])-(t[1]+t[3]+t[5]))};
    const double eps[4]={.15,.25,.15,.03};
    r->unmet=0;
    for(unsigned k=0;k<4;k++){
        double e=actual[k]-r->demand[k];
        if(!inside8(e,-2.e6,2.e6)) return false;
        r->residual[k]=e;
        if(!inside8(e,-eps[k],eps[k])) r->unmet|=1u<<k;
    }
    /* First-order optimality check using reconstructed force and moments.
       Fixed variables have no feasible direction. This cannot validate the law. */
    for(unsigned j=0;j<6;j++){
        if(i->isolated&(1u<<j)) continue;
        double dy=(j<3?1.:-1.)*(j%3==0?4.:j%3==1?1.7:1.1);
        double dx=j%3==2?-1.4:.7;
        double yaw=(j%2==0?.08:-.08);
        double grad=r->residual[0]+4.*(dy+s->y)*r->residual[1]
            +4.*(dx-s->x)*r->residual[2]+16.*yaw*r->residual[3]
            +9.e-6*(t[j]-s->prior[j]);
        double change=t[j]-s->prior[j];
        bool can_raise=t[j]<i->cap[j]-1.e-8 && change<1200.-1.e-8;
        bool can_lower=t[j]>1.e-8 && change> -1200.+1.e-8;
        if((can_raise && grad< -1.e-5)||(can_lower && grad>1.e-5)) return false;
    }
    return true;
}

