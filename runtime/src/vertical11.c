/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "vertical11.h"
#include <math.h>

void v11_reset(V11State *s)
{
    if(s)*s=(V11State){.initialized=true};
}
void v11_outage_trial_reset(V11State *s)
{
    v11_reset(s);
    if(s)s->allow_outage=true;
}
static unsigned fail(V11State *s,unsigned fault)
{
    if(!s->fault)s->fault=fault;
    return s->fault;
}

unsigned v11_observe(V11State *s,unsigned frame,const V11Pair *pair)
{
    if(!s)return V11_DATA;
    if(s->fault)return s->fault;
    if(!s->initialized||!pair)return fail(s,V11_DATA);
    if(frame!=s->next)return fail(s,V11_SEQUENCE);
    /* Do not silently re-anchor the integrator using its cross-check. */
    if(frame>=V11_MAX_FRAMES)return fail(s,V11_EXPIRED);
    const V11Sample *z=&pair->local_down_m,*v=&pair->doppler_down_mps;
    if(z->domain!=1u||v->domain!=2u)return fail(s,V11_SOURCE);
    unsigned lost=s->lost|(!z->valid?1u:0u)|(!v->valid?2u:0u);
    if(lost&&(!frame||!s->allow_outage||lost==3u))return fail(s,V11_SOURCE);
    const uint64_t now=(uint64_t)frame*V11_PERIOD_US;
    const V11Sample *sensors[]={z,v};
    for(unsigned i=0;i<2;i++){
        if(lost&(1u<<i))continue;
        const V11Sample *x=sensors[i];
        if(x->frame!=frame)return fail(s,V11_SEQUENCE);
        if(x->time_us>now||now-x->time_us>V11_MAX_AGE_US||
           (frame&&x->time_us<=s->last_us[i]))return fail(s,V11_AGE);
    }
    if(!((lost==1u||fabs(z->value)<=250.)&&(lost==2u||fabs(v->value)<=15.)&&
         fabs(s->integral_m)<=250.&&fabs(s->last_rate)<=15.))return fail(s,V11_DATA);
    if(lost==2u){
        if(!s->lost){
            s->track_at_loss=s->integral_m+s->residual_m;
            s->rate_integral=0.;
        }
        s->lost=lost;
        s->integral_m=z->value;
        s->last_us[0]=z->time_us;
        s->residual_m=0.;
        s->next++;
        return V11_OK;
    }
    double integrated=s->integral_m;
    if(frame){
        const double dt=(double)(v->time_us-s->last_us[1])*1e-6;
        if(fabs(v->value-s->last_rate)>.03+35.*dt)return fail(s,V11_DATA);
        integrated+=.5*(s->last_rate+v->value)*dt;
    }
    /* Compare at the capture time of the absolute tracker. */
    s->lost=lost;
    s->residual_m=0.;
    if(!lost){
        double skew=((double)z->time_us-(double)v->time_us)*1e-6;
        s->residual_m=z->value-(integrated+v->value*skew);
        s->last_us[0]=z->time_us;
    }
    if(!(fabs(s->residual_m)<=.085))return fail(s,V11_DISAGREE);
    s->integral_m=integrated;
    s->last_rate=v->value;
    s->last_us[1]=v->time_us;
    s->next++;
    return V11_OK;
}

unsigned v11_compare(V11State *s,const double down[4],const double rate[3],unsigned valid)
{
    if(!s)return V11_DATA;
    if(s->fault)return s->fault;
    if(!s->initialized||!s->next||!down||!rate||valid>15u)return fail(s,V11_DATA);
    if(s->compared+1u!=s->next)return fail(s,V11_SEQUENCE);
    s->compared++;
    /* A coherent ramp on absolute and independent rate measurements is
     * still observable if at least two other vertical rates disagree. */
    /* If Doppler is lost, compare actual tracker displacement with a
     * trapezoidal integral of agreeing primary rates. Never label those
     * rates as independent. Refuse source substitution from a sole lane. */
    if(s->lost==2u){
        double values[3];
        unsigned n=0;
        for(unsigned i=0;i<3;i++)if(valid&(1u<<i)){
            if(!(fabs(rate[i])<=15.))return fail(s,V11_DATA);
            unsigned k=n++;
            while(k&&rate[i]<values[k-1]){values[k]=values[k-1];k--;}
            values[k]=rate[i];
        }
        if(n<2u)return fail(s,V11_UNOBSERVABLE);
        if(values[n-1u]-values[0]>.10)return fail(s,V11_RATE);
        double speed=n==3u?values[1]:.5*(values[0]+values[1]);
        s->rate_integral+=.0025*(speed+s->last_rate);
        s->last_rate=speed;
        s->residual_m=s->integral_m-s->track_at_loss-s->rate_integral;
        if(!(fabs(s->residual_m)<=.085))return fail(s,V11_DISAGREE);
    }
    unsigned inconsistent=0;
    for(unsigned i=0;i<3;i++)if(valid&(1u<<i)){
        if(!isfinite(rate[i]))return fail(s,V11_DATA);
        if(fabs(rate[i]-s->last_rate)>.05)inconsistent++;
    }
    if(inconsistent>=2u){
        if(++s->bad_rate>=20u)return fail(s,V11_RATE);
    }else s->bad_rate=0;
    s->divergent=0;
    s->max_error_m=0.;
    for(unsigned i=0;i<4;i++){
        unsigned bit=1u<<i;
        if(!(valid&bit)){s->sustained[i]=0;continue;}
        double d=fabs(down[i]-s->integral_m);
        if(!isfinite(d))return fail(s,V11_DATA);
        s->max_error_m=fmax(s->max_error_m,d);
        if(d>.06){
            if(s->sustained[i]<10u)s->sustained[i]++;
        }else s->sustained[i]=0;
        if(d>.15||s->sustained[i]>=10u)s->divergent|=bit;
    }
    s->latched|=s->divergent;
    if(s->lost){
        unsigned anchors=0;
        for(unsigned i=0;i<3;i++)if((valid&~s->latched)&(1u<<i)){
            if(fabs(rate[i]-s->last_rate)<=.10&&fabs(down[i]-s->integral_m)<=.10)anchors++;
        }
        if(anchors<2u)return fail(s,V11_UNOBSERVABLE);
    }
    return V11_OK;
}

V11Pair v11_instruments(unsigned frame,double down,double speed)
{
    const uint64_t t=(uint64_t)frame*V11_PERIOD_US;
    /* Local position and a separate vertical-speed encoding. Both still
     * share the same simulated vehicle, timing path and process image. */
    return (V11Pair){
        .local_down_m={t,frame,1,round(down*500.)/500.,true},
        .doppler_down_mps={t,frame,2,round(speed*10000.)/10000.,true}
    };
}

unsigned v11_motion(V11State *s,const double down_accel[3],unsigned valid)
{
    if(!s)return V11_DATA;
    if(s->fault)return s->fault;
    if(!s->initialized||!down_accel||valid>7u)return fail(s,V11_DATA);
    if(!s->next||s->checked+1u!=s->next||s->compared!=s->next)return fail(s,V11_SEQUENCE);
    s->checked++;
    double sample[3]={0};
    unsigned n=0;
    for(unsigned i=0;i<3;i++)if(valid&(1u<<i)){
        double a=down_accel[i];
        if(!(fabs(a)<35.))return fail(s,V11_DATA);
        unsigned k=n++;
        while(k&&a<sample[k-1]){sample[k]=sample[k-1];k--;}
        sample[k]=a;
    }
    if(n<2u){
        s->primed=false;
        s->mismatch=0;
        s->started[0]=s->started[1]=0;
        return V11_OK;
    }
    double a=n==3u?sample[1]:.5*(sample[0]+sample[1]);
    unsigned frame=s->checked-1u;
    s->closure=0.;
    for(unsigned i=0;i<2;i++){
        if(frame%800u==400u*i||(!s->primed&&i==0u)){
            s->anchor_v[i]=s->last_rate;
            s->delta_v[i]=0.;
            s->started[i]=1u;
        }else if(s->started[i]){
            s->delta_v[i]+=.0025*(a+s->previous_accel);
            double residual=s->last_rate-s->anchor_v[i]-s->delta_v[i];
            if(!isfinite(residual))return fail(s,V11_DATA);
            if(fabs(residual)>fabs(s->closure))s->closure=residual;
        }
    }
    s->primed=true;
    s->previous_accel=a;
    if(fabs(s->closure)>.045){
        if(++s->mismatch>=20u)return fail(s,V11_INERTIAL);
    }else s->mismatch=0;
    return V11_OK;
}
