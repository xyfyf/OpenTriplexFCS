#include "frame.h"
/* Reproduce V0.7 study option 3. Fixed zero position reference. */
void law8(const State8 *s,const Snapshot8 *i,double d[4])
{
    const double m=s->profile==610?2177.243376:2400.;
    double a=-.65*i->xyz[0]-1.45*i->vel[0];
    double b=-.65*i->xyz[1]-1.45*i->vel[1];
    double roll=(-a*i->sn+b*i->cs)/9.80665;
    double pitch=-(a*i->cs+b*i->sn)/9.80665;
    const double cap=.10471975511965977;
    double norm=roll*roll+pitch*pitch;
    if(norm>cap*cap){
        /* Bounded iterations for the declared input range. */
        double r=norm>1?norm:1;
        for(unsigned k=0;k<15;k++) r=.5*(r+norm/r);
        roll*=cap/r;
        pitch*=cap/r;
    }
    d[0]=m*9.80665+m*clip8(1.45*i->xyz[2]+1.95*i->vel[2],-1,1);
    d[1]=-4800*(20.25*(i->rpy[0]-roll)+7.2*i->rates[0]);
    d[2]=-6200*(20.25*(i->rpy[1]-pitch)+7.2*i->rates[1]);
    d[3]=-8700*(.50*i->rpy[2]+1.15*i->rates[2]);
}
