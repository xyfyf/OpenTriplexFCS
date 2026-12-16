/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "drift11.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#ifdef NDEBUG
#error Test assertions required
#endif
int main(void)
{
    D11State s={0};
    double v[2]={3.,-1.},a[2]={1.5,-2.};
    for(unsigned k=0;k<2200;k++){
        assert(d11_consistent(&s,k,v,a)&&s.error<1.e-10);
        v[0]+=.005*a[0];v[1]+=.005*a[1];
    }
    for(unsigned i=0;i<200;i++){
        D11State m={0};
        unsigned stopped=0;
        for(unsigned k=0;k<500;k++){
            double speed[2]={0},offset[2]={0};
            if(k>=200u+i)offset[i%2]=i%3?.5:-.5;
            if(!d11_consistent(&m,k,speed,offset)){
                stopped=k;
                assert(!d11_consistent(&m,k+1,speed,offset));
                break;
            }
        }
        assert(stopped>200u+i&&stopped<=260u+i);
    }
    s=(D11State){0};
    assert(!d11_consistent(&s,1,v,a)&&!d11_consistent(&s,0,v,a));
    s=(D11State){0};v[1]=NAN;
    assert(!d11_consistent(&s,0,v,a));
    s=(D11State){0};a[1]=INFINITY;v[1]=0.;
    assert(!d11_consistent(&s,0,v,a)&&!d11_consistent(NULL,0,v,a));
    puts("PASS two staggered velocity windows, 200 onset phases and invalid input.");
    return 0;
}
