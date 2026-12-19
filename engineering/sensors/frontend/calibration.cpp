#include "bus.h"

void cal_identity(ImuCal *c)
{
    for(unsigned i=0;i<3;i++) {
        c->axis[i]=(int8_t)(i+1);
        c->a_bias[i]=0; c->w_bias[i]=0;
        c->a_scale[i]=1; c->w_scale[i]=1; c->w_slope[i]=0;
    }
    c->ref_c=25;
}

bool cal_valid(const ImuCal *c)
{
    if(!fits(c->ref_c,-40,85)) return false;
    unsigned used=0;
    int parity=1;
    int index[3];
    for(unsigned i=0;i<3;i++) {
        int n=c->axis[i];
        if(n<0) { parity=-parity; n=-n; }
        if(n<1 || n>3 || (used&(1u<<n))) return false;
        used|=1u<<n;
        index[i]=n;
        for(unsigned j=0;j<i;j++) if(index[j]>n) parity=-parity;
        if(!fits(c->a_bias[i],-2,2) || !fits(c->w_bias[i],-.2f,.2f) ||
           !fits(c->a_scale[i],.8f,1.2f) || !fits(c->w_scale[i],.8f,1.2f) ||
           !fits(c->w_slope[i],-.01f,.01f)) return false;
    }
    return parity==1; /* Reject reflections and repeated axes. */
}

SResult cal_apply(const ImuCal *c,const ImuData *in,ImuData *out)
{
    if(!cal_valid(c)) return S_CONFIG;
    if(!fits(in->temp_c,-40,85)) return S_BAD;
    ImuData value;
    value.us=in->us; value.temp_c=in->temp_c;
    for(unsigned i=0;i<3;i++) {
        int axis=c->axis[i];
        unsigned j=(unsigned)(axis<0?-axis:axis)-1u;
        float sign=axis<0?-1.0f:1.0f;
        float bias=c->w_bias[j]+(in->temp_c-c->ref_c)*c->w_slope[j];
        value.w[i]=sign*(in->w[j]-bias)*c->w_scale[j];
        value.a[i]=sign*(in->a[j]-c->a_bias[j])*c->a_scale[j];
        if(!fits(value.a[i],-50,50) || !fits(value.w[i],-12,12)) return S_BAD;
    }
    *out=value;
    return S_OK;
}
