#include "frame.h"
/* Box constrained regularized least squares. Work space is caller-local. */
static bool free_solve(double h[6][6],const double g[6],const int active[6],
                       const double t[6],double candidate[6])
{
    double m[6][7]={{0}};
    for(unsigned j=0;j<6;j++){
        if(active[j]){
            m[j][j]=1;
            m[j][6]=t[j];
        }else{
            m[j][6]=g[j];
            for(unsigned k=0;k<6;k++){
                if(active[k]) m[j][6]-=h[j][k]*t[k];
                else m[j][k]=h[j][k];
            }
        }
    }
    /* Reduced normal matrix is positive definite due to regularization. */
    for(unsigned j=0;j<6;j++){
        if(!inside8(m[j][j],1e-9,1e4)) return false;
        for(unsigned k=j+1;k<6;k++){
            double q=m[k][j]/m[j][j];
            for(unsigned n=j+1;n<=6;n++) m[k][n]-=q*m[j][n];
        }
    }
    for(int j=5;j>=0;j--){
        double rhs=m[j][6];
        for(int k=j+1;k<6;k++) rhs-=m[j][k]*candidate[k];
        candidate[j]=rhs/m[j][j];
        if(!inside8(candidate[j],-1e9,1e9)) return false;
    }
    return true;
}
int t6_allocate(double x,double y,const double d[4],const double prior[6],
                const Bounds8 *b,double t[6])
{
    const double ax[6]={.7,.7,-1.4,.7,.7,-1.4};
    const double ay[6]={4,1.7,1.1,-4,-1.7,-1.1};
    const double q[6]={.08,-.08,.08,-.08,.08,-.08};
    double h[6][6],g[6],candidate[6];
    int active[6]={};
    for(unsigned j=0;j<6;j++){
        if(!inside8(b->lo[j],0,b->hi[j])||!inside8(b->hi[j],0,12000)) return 0;
        t[j]=clip8(prior[j],b->lo[j],b->hi[j]);
        if(b->lo[j]==b->hi[j]) active[j]=2;
        g[j]=d[0]+4*(ay[j]+y)*d[1]+4*(ax[j]-x)*d[2]+16*q[j]*d[3]+9e-6*prior[j];
        for(unsigned k=0;k<6;k++)
            h[j][k]=1+4*(ay[j]+y)*(ay[k]+y)+4*(ax[j]-x)*(ax[k]-x)
                    +16*q[j]*q[k]+(j==k?9e-6:0.);
    }
    for(int n=1;n<=64;n++){
        if(!free_solve(h,g,active,t,candidate)) return 0;
        double alpha=1;
        unsigned hit=6;
        int sign=0;
        for(unsigned j=0;j<6;j++) if(!active[j]){
            double v=candidate[j],p=clip8(v,b->lo[j],b->hi[j]);
            if(v!=p){
                double f=(p-t[j])/(v-t[j]);
                if(f<=alpha){alpha=f;hit=j;sign=v<p?-1:1;}
            }
        }
        for(unsigned j=0;j<6;j++) if(!active[j])
            t[j]=clip8(t[j]+alpha*(candidate[j]-t[j]),b->lo[j],b->hi[j]);
        if(hit<6){
            active[hit]=sign;
            t[hit]=sign<0?b->lo[hit]:b->hi[hit];
            continue;
        }
        double worst=1.e-7;
        unsigned release=6;
        for(unsigned j=0;j<6;j++) if(active[j]!=2){
            double grad=-g[j];
            for(unsigned k=0;k<6;k++) grad+=h[j][k]*t[k];
            if(!inside8(grad,-1e10,1e10)) return 0;
            if(!active[j] && !inside8(grad,-1.e-6,1.e-6)) return 0;
            if(grad*active[j]>worst){worst=grad*active[j];release=j;}
        }
        if(release==6) return n;
        active[release]=0;
    }
    return 0;
}
