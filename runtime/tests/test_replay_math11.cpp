/* SPDX-License-Identifier: GPL-3.0-or-later
 * Exercise the optional SIL replay math even in a default host build. */
#ifndef OTF11_REPLAY_MATH
#define OTF11_REPLAY_MATH 1
#endif
#include "../src/replay_math11.h"
#include <assert.h>
#include <stdio.h>

static void close_enough(double actual,double reference)
{
    assert(isfinite(actual)&&isfinite(reference));
    assert(fabs(actual-reference)<=8.*DBL_EPSILON*fmax(1.,fabs(reference)));
}

int main(void)
{
    assert(isnan(rm11_sin(INFINITY))&&isnan(rm11_atan2(NAN,1.)));
    assert(isnan(rm11_hypot(0.,INFINITY))&&isnan(rm11_asin(1.01)));
    assert(isnan(rm11_cos(-8.01))&&isnan(rm11_tan(1.01)));
    assert(signbit(rm11_sin(-0.))&&signbit(rm11_tan(-0.)));
    assert(signbit(rm11_asin(-0.))&&signbit(rm11_atan2(-0.,0.)));
    assert(!signbit(rm11_hypot(-0.,0.)));
    assert(rm11_atan2(0.,-0.)==0x1.921fb54442d18p1);
    assert(rm11_atan2(-0.,-0.)== -0x1.921fb54442d18p1);
    for(int i=-32768;i<=32768;i++){
        double x=(double)i/32768.;
        close_enough(rm11_sin(8.*x),sin(8.*x));
        close_enough(rm11_cos(8.*x),cos(8.*x));
        close_enough(rm11_tan(x),tan(x));
        close_enough(rm11_asin(x),asin(x));
        close_enough(rm11_atan2(x,1.-2.*fabs(x)),atan2(x,1.-2.*fabs(x)));
        close_enough(rm11_hypot(50000.*x,3021.),hypot(50000.*x,3021.));
    }
    for(int n=-5;n<=5;n++){
        double b=0x1.921fb54442d18p0*(double)n;
        double corners[]={nextafter(b,-INFINITY),b,nextafter(b,INFINITY)};
        for(unsigned i=0;i<3;i++){
            close_enough(rm11_sin(corners[i]),sin(corners[i]));
            close_enough(rm11_cos(corners[i]),cos(corners[i]));
        }
    }
    puts("PASS bounded replay arithmetic vs host libm: 65537 points and boundary checks.");
    return 0;
}
