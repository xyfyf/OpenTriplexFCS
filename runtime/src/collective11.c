/* SPDX-License-Identifier: GPL-3.0-or-later
 * Attainable collective interval at fixed moments with one unavailable
 * station. Use zero surface deflections and the current measured axes.
 * Enumeration is bounded at 10 sets of free variables x 4 bound choices. */
#include "tilt_internal.h"

static double triple(const double a[3],const double b[3],const double c[3])
{
    return a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])
           +a[2]*(b[0]*c[1]-b[1]*c[0]);
}
bool f11_collective(const F11Problem *p,double *lower,double *upper)
{
    if(!p||!lower||!upper||lower==upper)return false;
    double a[5][3],hi[5];
    for(unsigned k=1;k<=3;k++)if(!valid(p->target[k],-1.e6,1.e6))return false;
    for(unsigned j=6;j<10;j++)
        if(!valid(p->lo[j],-.6,0.)||!valid(p->hi[j],0.,.6))return false;
    unsigned n=0;
    for(unsigned j=0;j<6;j++){
        if(p->lo[j]!=0.||p->b[0][j]!=1.||!valid(p->hi[j],0.,7000.))return false;
        if(p->hi[j]==0.)continue;
        if(n==5u)return false;
        for(unsigned i=0;i<3;i++){
            a[n][i]=p->b[i+1][j];
            if(!valid(a[n][i],-10.,10.))return false;
        }
        hi[n++]=p->hi[j];
    }
    if(n!=5u)return false;
    double min=42000.,max=0.;
    for(unsigned i=0;i<4;i++)for(unsigned j=i+1;j<5;j++){
        unsigned f[3],count=0;
        for(unsigned m=0;m<5;m++)if(m!=i&&m!=j)f[count++]=m;
        double *b=a[f[0]],*c=a[f[1]],*d=a[f[2]];
        double det=triple(b,c,d);
        if(fabs(det)<1.e-8)continue;
        for(unsigned mask=0;mask<4;mask++){
            double x[5],r[3];
            x[i]=mask&1u?hi[i]:0.;
            x[j]=mask&2u?hi[j]:0.;
            for(unsigned k=0;k<3;k++)r[k]=p->target[k+1]-a[i][k]*x[i]-a[j][k]*x[j];
            x[f[0]]=triple(r,c,d)/det;
            x[f[1]]=triple(b,r,d)/det;
            x[f[2]]=triple(b,c,r)/det;
            bool ok=true;
            double total=0.;
            for(unsigned k=0;k<5;k++){
                if(!valid(x[k],-1.e-7,hi[k]+1.e-7)){ok=false;break;}
                x[k]=bound(x[k],0.,hi[k]);
                total+=x[k];
            }
            if(!ok)continue;
            for(unsigned m=0;m<3;m++){
                double residual=p->target[m+1];
                for(unsigned k=0;k<5;k++)residual-=a[k][m]*x[k];
                if(!(fabs(residual)<1.e-6))ok=false;
            }
            if(ok){min=fmin(min,total);max=fmax(max,total);}
        }
    }
    if(min>max)return false;
    *lower=min;
    *upper=max;
    return true;
}
