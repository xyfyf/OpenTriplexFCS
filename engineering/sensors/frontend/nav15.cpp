/* Local flat-earth right multiplicative error-state Kalman filter.
   Nominal orientation maps FRD body to NED. IMU bias errors are body-frame.
   Basic first-order discretization only. Assumes local, near-level alignment
   at rest, known magnetic reference and colocated synchronized sensors. */
#include "nav15.h"
#include "bus.h"

static void product(float q[4],const float d[3])
{
    float a=q[0],b=q[1],c=q[2],e=q[3];
    float x=.5f*d[0],y=.5f*d[1],z=.5f*d[2];
    q[0]=a-b*x-c*y-e*z; q[1]=b+a*x+c*z-e*y;
    q[2]=c+a*y+e*x-b*z; q[3]=e+a*z+b*y-c*x;
    float norm=0;
    for(unsigned j=0;j<4;j++) norm+=q[j]*q[j];
    /* Applies only to small increments and previously unit quaternions. */
    float inv=1;
    for(unsigned i=0;i<4;i++) inv*=1.5f-.5f*norm*inv*inv;
    for(unsigned j=0;j<4;j++) q[j]*=inv;
}

static void rotation(const float q[4],float r[3][3])
{
    float a=q[0],b=q[1],c=q[2],d=q[3];
    r[0][0]=1-2*(c*c+d*d); r[0][1]=2*(b*c-a*d); r[0][2]=2*(b*d+a*c);
    r[1][0]=2*(b*c+a*d); r[1][1]=1-2*(b*b+d*d); r[1][2]=2*(c*d-a*b);
    r[2][0]=2*(b*d-a*c); r[2][1]=2*(c*d+a*b); r[2][2]=1-2*(b*b+c*c);
}
static void skew(const float x[3],float m[3][3])
{
    m[0][0]=0; m[0][1]=-x[2]; m[0][2]=x[1];
    m[1][0]=x[2]; m[1][1]=0; m[1][2]=-x[0];
    m[2][0]=-x[1]; m[2][1]=x[0]; m[2][2]=0;
}
static bool healthy(const Nav15 *s)
{
    float n=0;
    for(unsigned j=0;j<4;j++) n+=s->q[j]*s->q[j];
    if(!fits(n,.9999f,1.0001f)) return false;
    for(unsigned j=0;j<3;j++) {
        if(!fits(s->p[j],-5000,5000) || !fits(s->v[j],-120,120) ||
           !fits(s->ba[j],-2,2) || !fits(s->bg[j],-.2f,.2f)) return false;
    }
    for(unsigned j=0;j<NERR;j++) {
        if(!fits(s->cov[j][j],1e-12f,1e5f)) return false;
        for(unsigned i=0;i<NERR;i++) if(!fits(s->cov[j][i],-1e5f,1e5f)) return false;
    }
    return true;
}
bool nav15_init(Nav15 *s,const NavOrigin *o,uint32_t start)
{
    for(size_t i=0;i<sizeof *s;i++) ((unsigned char *)s)[i]=0;
    if(!fits(o->cos_lat,.1f,1) || !fits(o->p0,30000,110000)) return false;
    float total=0;
    for(unsigned j=0;j<3;j++) total+=o->field[j]*o->field[j];
    if(!fits(total,100,6400)) return false;
    s->ref=*o;
    s->q[0]=1; s->now=start;
    const float var[5]={4.0f,.25f,.0025f,.01f,.0001f};
    for(unsigned j=0;j<NERR;j++) s->cov[j][j]=var[j/3];
    s->started=true;
    return true;
}

/* Compute F P F^T with bounded storage, then restore symmetry. */
static void transport(Nav15 *s,float f[NERR][NERR])
{
    float tmp[NERR][NERR];
    for(unsigned i=0;i<NERR;i++) {
        for(unsigned j=0;j<NERR;j++) tmp[i][j]=0;
        for(unsigned k=0;k<NERR;k++) {
            float a=f[i][k];
            if(a!=0) for(unsigned j=0;j<NERR;j++) tmp[i][j]+=a*s->cov[k][j];
        }
    }
    for(unsigned i=0;i<NERR;i++) {
        for(unsigned j=0;j<=i;j++) {
            float val=0;
            for(unsigned k=0;k<NERR;k++) val+=tmp[i][k]*f[j][k];
            s->cov[i][j]=val; s->cov[j][i]=val;
        }
    }
}

static bool predict(Nav15 *s,const ImuData *m)
{
    uint32_t elapsed=m->us-s->now;
    if(elapsed<1000u || elapsed>10000u) return false;
    float dt=(float)elapsed*1e-6f;
    float a[3],w[3],d[3],r[3][3],sa[3][3],sw[3][3];
    for(unsigned j=0;j<3;j++) {
        if(!fits(m->a[j],-40,40) || !fits(m->w[j],-8,8)) return false;
        a[j]=m->a[j]-s->ba[j];
        w[j]=m->w[j]-s->bg[j];
        d[j]=w[j]*dt;
    }
    rotation(s->q,r);
    skew(a,sa); skew(w,sw);
    float f[NERR][NERR]={{0}};
    for(unsigned i=0;i<NERR;i++) f[i][i]=1;
    for(unsigned i=0;i<3;i++) {
        float acc=i==2?9.80665f:0.0f;
        f[i][VEL_ERR+i]=dt;
        f[ROT_ERR+i][BG_ERR+i]=-dt;
        for(unsigned j=0;j<3;j++) {
            acc+=r[i][j]*a[j];
            f[VEL_ERR+i][BA_ERR+j]=-r[i][j]*dt;
            f[ROT_ERR+i][ROT_ERR+j]-=sw[i][j]*dt;
            for(unsigned k=0;k<3;k++) f[VEL_ERR+i][ROT_ERR+j]-=r[i][k]*sa[k][j]*dt;
        }
        s->p[i]+=dt*(s->v[i]+.5f*dt*acc);
        s->v[i]+=dt*acc;
    }
    product(s->q,d);
    transport(s,f);
    const float density[5]={0,.0025f,4e-6f,1e-6f,1e-8f};
    for(unsigned j=0;j<NERR;j++) s->cov[j][j]+=dt*density[j/3];
    s->now=m->us;
    return healthy(s);
}

typedef struct {
    float h[6][NERR],res[6],var[6];
    unsigned n;
} Observation;

static bool correct(Nav15 *s,const Observation *z)
{
    float dx[NERR]={};
    /* Reject the entire sensor group before mutating the state. Each
       innovation is checked against its marginal variance, not a chi2
       test of the full correlated group. */
    for(unsigned row=0;row<z->n;row++) {
        const float *h=z->h[row];
        float v=z->var[row];
        for(unsigned i=0;i<NERR;i++) if(h[i]!=0)
            for(unsigned j=0;j<NERR;j++) v+=h[i]*s->cov[i][j]*h[j];
        if(!fits(v,1e-10f,1e7f) || !(z->res[row]*z->res[row]<=25*v)) return false;
    }
    /* Scalar sequential updates with diagonal measurement noise. */
    for(unsigned row=0;row<z->n;row++) {
        const float *h=z->h[row];
        float ph[NERR]={},res=z->res[row],v=z->var[row];
        for(unsigned j=0;j<NERR;j++) if(h[j]!=0) {
            res-=h[j]*dx[j];
            for(unsigned i=0;i<NERR;i++) ph[i]+=s->cov[i][j]*h[j];
        }
        for(unsigned j=0;j<NERR;j++) v+=h[j]*ph[j];
        if(!fits(v,1e-10f,1e7f)) { s->failed=true; return false; }
        for(unsigned i=0;i<NERR;i++) {
            float ki=ph[i]/v;
            dx[i]+=ki*res;
            for(unsigned j=0;j<=i;j++) {
                float kj=ph[j]/v;
                float a=s->cov[i][j]-ki*ph[j]-kj*ph[i]+ki*v*kj;
                s->cov[i][j]=a; s->cov[j][i]=a;
            }
        }
    }
    for(unsigned i=0;i<3;i++) {
        if(!fits(dx[ROT_ERR+i],-.25f,.25f)) { s->failed=true;return false; }
        s->p[i]+=dx[i]; s->v[i]+=dx[VEL_ERR+i];
        s->ba[i]+=dx[BA_ERR+i]; s->bg[i]+=dx[BG_ERR+i];
    }
    product(s->q,dx+ROT_ERR);
    float reset[NERR][NERR]={{0}},sr[3][3];
    skew(dx+ROT_ERR,sr);
    for(unsigned i=0;i<NERR;i++) reset[i][i]=1;
    for(unsigned i=0;i<3;i++) for(unsigned j=0;j<3;j++)
        reset[ROT_ERR+i][ROT_ERR+j]-=.5f*sr[i][j];
    transport(s,reset);
    return true;
}
#include "nav_update.inc"
