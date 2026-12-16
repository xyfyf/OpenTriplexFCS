/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "drift11.h"
#include <limits.h>
#include <math.h>
#include "replay_math11.h"

bool d11_consistent(D11State *s,unsigned k,const double v[2],const double a[2])
{
    if(!s||s->invalid)return false;
    if(!a||!v||s->next!=k||k==UINT_MAX){s->invalid=true;return false;}
    for(unsigned i=0;i<2;i++){
        if(!(fabs(a[i])<35.&&fabs(v[i])<120.)){s->invalid=true;return false;}
    }
    s->error=0.;
    for(unsigned j=0;j<2;j++){
        if(k<100u*j)continue;
        double residual[2];
        for(unsigned i=0;i<2;i++){
            if(k%200u==100u*j){
                s->delta[j][i]=0.;
                s->anchor[j][i]=v[i];
            }else s->delta[j][i]+=.0025*(a[i]+s->previous[i]);
            residual[i]=v[i]-s->anchor[j][i]-s->delta[j][i];
        }
        double norm=rm11_hypot(residual[0],residual[1]);
        if(!isfinite(norm)){s->invalid=true;return false;}
        s->error=fmax(s->error,norm);
    }
    for(unsigned i=0;i<2;i++)s->previous[i]=a[i];
    s->next++;
    if(s->error>.12){
        if(++s->mismatch>=8u)s->invalid=true;
    }else s->mismatch=0u;
    return !s->invalid;
}
