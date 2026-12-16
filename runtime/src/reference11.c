/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "mission11.h"
#include "tilt_internal.h"

const char *m11_phase(unsigned n)
{
    static const char *const names[]={"hover","climb","level","outbound","cruise","inbound",
                                       "stabilize","descent","final","abort","forward","fixed","retain"};
    return n<=M11_RETAIN?names[n]:"unknown";
}
const char *m11_code(unsigned n)
{
    static const char *const names[]={"OK","INPUT","SEQUENCE","SENSORS","VERTICAL","AIRDATA",
        "CONTROL","QUORUM","EFFECTOR","POWER","LIMIT","NUMERIC","ENVELOPE","ENERGY","NO_EXIT","DELIVERY"};
    return n<=M11_DELIVERY?names[n]:"UNKNOWN";
}
static double ramp(double t,double duration,double speed,double *a)
{
    const double tau=4.;
    double x=bound(t,0.,duration),acc=speed/(duration-tau);
    *a=acc*fmin(fmin(1.,x/tau),(duration-x)/tau);
    if(x<tau)return .5*acc*x*x/tau;
    if(x>duration-tau)return speed-.5*acc*(duration-x)*(duration-x)/tau;
    return acc*(x-.5*tau);
}
bool m11_reference(unsigned frame,double cruise_mps,F11Target *r,unsigned *phase)
{
    if(!r||!phase||frame>=M11_FRAMES||!valid(cruise_mps,40.,75.))return false;
    *r=(F11Target){0};
    double t=(double)frame*F11_DT;
    double climb=bound((t-2.)/12.,0.,1.),descent=bound((t-119.)/13.,0.,1.);
    double increase,decrease;
    r->altitude=12.*smooth(t,2.,14.)-10.*smooth(t,119.,132.);
    r->climb=6.*climb*(1.-climb)-(60./13.)*descent*(1.-descent);
    r->speed=ramp(t-18.,38.,cruise_mps,&increase)-ramp(t-65.,48.,cruise_mps,&decrease);
    r->acceleration=increase-decrease;
    *phase=t<2.?M11_HOVER:t<14.?M11_CLIMB:t<18.?M11_LEVEL:
           t<56.?M11_OUTBOUND:t<65.?M11_CRUISE:t<113.?M11_INBOUND:
           t<119.?M11_STABILIZE:t<132.?M11_DESCENT:M11_FINAL;
    return true;
}
