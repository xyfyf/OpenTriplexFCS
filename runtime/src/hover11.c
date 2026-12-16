/* SPDX-License-Identifier: GPL-3.0-or-later
 * Minimum equal static station rating. Enumerate vertices of
 * A t = [mg,0,0,0], 0 <= t_i <= fraction_i b. At a non-singular vertex three
 * station values can be free and one column multiplies the peak b.
 * A feasible dual with sum(fraction_i max(0,A_i' y)) <= 1 certifies a lower bound.
 * This model has zero tilt, no surface lift or power constraint. */
#include "tilt_internal.h"

static bool solve(double a[4][5],double x[4])
{
    for(unsigned j=0;j<4;j++){
        unsigned best=j;
        for(unsigned i=j+1;i<4;i++)if(fabs(a[i][j])>fabs(a[best][j]))best=i;
        if(fabs(a[best][j])<1.e-10)return false;
        for(unsigned k=j;k<5;k++){
            double tmp=a[j][k];a[j][k]=a[best][k];a[best][k]=tmp;
        }
        double divisor=a[j][j];
        for(unsigned k=j;k<5;k++)a[j][k]/=divisor;
        for(unsigned i=0;i<4;i++)if(i!=j){
            double factor=a[i][j];
            for(unsigned k=j;k<5;k++)a[i][k]-=factor*a[j][k];
        }
    }
    for(unsigned i=0;i<4;i++)x[i]=a[i][4];
    return true;
}
static bool vertex(double a[4][6],double weight,unsigned active,unsigned free_set,
                   unsigned upper,const double fraction[6],F11Hover *h)
{
    double primal[4][5]={{0}},dual[4][5]={{0}};
    unsigned k=0;
    for(unsigned j=0;j<6;j++){
        unsigned bit=1u<<j;
        for(unsigned i=0;i<4;i++){
            if(free_set&bit)primal[i][k]=a[i][j];
            if(upper&bit)primal[i][3]+=a[i][j]*fraction[j];
        }
        if(free_set&bit)k++;
    }
    for(unsigned i=0;i<4;i++)for(unsigned j=0;j<4;j++)dual[i][j]=primal[j][i];
    primal[0][4]=weight;
    dual[3][4]=1.;
    double x[4];
    if(!solve(primal,x)||!solve(dual,h->dual)||!(x[3]>0.))return false;
    k=0;
    double support=0.;
    for(unsigned j=0;j<6;j++){
        unsigned bit=1u<<j;
        double cap=x[3]*fraction[j];
        double t=(free_set&bit)?x[k++]:(upper&bit)?cap:0.;
        if(!valid(t,-1.e-7,cap+1.e-7))return false;
        h->thrust[j]=bound(t,0.,cap);
        double c=0.;
        for(unsigned i=0;i<4;i++)c+=a[i][j]*h->dual[i];
        if(active&bit)support+=fraction[j]*fmax(0.,c);
    }
    if(!(support>0.))return false;
    for(unsigned i=0;i<4;i++){
        double residual=i?0.:weight;
        for(unsigned j=0;j<6;j++)residual-=a[i][j]*h->thrust[j];
        if(!(fabs(residual)<1.e-6))return false;
        h->dual[i]/=support;
    }
    h->lower_bound=weight*h->dual[0];
    h->cap_required=x[3];
    return fabs(h->cap_required-h->lower_bound)<1.e-6;
}
static bool screen(double mass,double cg_x,double cg_y,unsigned failed,double cap,
                   const double fraction[6],F11Hover *h)
{
    if(!h||!valid(mass,1600.,3000.)||!valid(cg_x,-.35,.35)||
       !valid(cg_y,-.35,.35)||!valid(cap,0.,15000.)||failed>63u||
       (failed&(failed-1u)))return false;
    double a[4][6];
    for(unsigned j=0;j<6;j++){
        a[0][j]=1.;
        a[1][j]=cg_y-station_y[j];
        a[2][j]=station_x[j]-cg_x;
        a[3][j]=reaction[j];
    }
    unsigned available=63u&~failed;
    for(unsigned i=0;i<4;i++)for(unsigned j=i+1;j<5;j++)for(unsigned k=j+1;k<6;k++){
        unsigned free_set=(1u<<i)|(1u<<j)|(1u<<k);
        if(free_set&failed)continue;
        unsigned rest=available&~free_set;
        for(unsigned hi=rest;hi;hi=(hi-1u)&rest){
            F11Hover candidate={0};
            if(!vertex(a,mass*F11_G,available,free_set,hi,fraction,&candidate))continue;
            candidate.attainable=candidate.cap_required<=cap+1.e-7;
            *h=candidate;
            return true;
        }
    }
    return false;
}

bool f11_hover(double mass,double cg_x,double cg_y,unsigned failed,double cap,F11Hover *h)
{
    const double fraction[6]={1.,1.,1.,1.,1.,1.};
    return screen(mass,cg_x,cg_y,failed,cap,fraction,h);
}
bool f11_supply_hover(double mass,double cg_x,double cg_y,unsigned layout,
                      unsigned lost,double cap,F11Hover *h)
{
    return f11_supply_hover_at(mass,cg_x,cg_y,layout,lost,cap,.5,h);
}
bool f11_supply_hover_at(double mass,double cg_x,double cg_y,unsigned layout,
                         unsigned lost,double cap,double retained,F11Hover *h)
{
    if(layout>1u||lost>15u||(lost&(lost-1u))||!valid(retained,.20,.70))return false;
    double fraction[6];
    for(unsigned j=0;j<6;j++)fraction[j]=f11_cap_at(layout,lost,j,retained)/7000.;
    return screen(mass,cg_x,cg_y,0,cap,fraction,h);
}
