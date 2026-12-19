#include "bus.h"

/* Short, near-level bench runs only. FRD accelerometer measures specific
   force, about [0,0,-g] at rest. No heading reference. No earth model. */
SResult hover_observe(HoverAhrs *state,const ImuData *imu,const Pressure *p,Sample *out)
{
    uint32_t dt=imu->us-state->prev_us;
    if(imu->us-p->us>35000u) return S_STALE;
    if(state->aligned && (dt==0 || dt>15000u)) return S_STALE;
    const float g=9.80665f;
    float ax=imu->a[0],ay=imu->a[1],az=imu->a[2];
    float norm2=ax*ax+ay*ay+az*az;
    if(!fits(norm2,25,225) || !fits(az,-15,-4)) return S_BAD;
    float roll0=-ay/g, pitch0=ax/g;
    if(!state->aligned && (!fits(norm2,88,105) ||
       !fits(roll0,-.20f,.20f) || !fits(pitch0,-.20f,.20f))) return S_BAD;
    float roll=state->aligned?state->rpy[0]:roll0;
    float pitch=state->aligned?state->rpy[1]:pitch0;
    float yaw=state->aligned?state->rpy[2]:0;
    if(state->aligned) {
        float sec=(float)dt*1e-6f;
        float p_rate=imu->w[0],q=imu->w[1],r=imu->w[2];
        float body_z=r+roll*q;
        pitch+=sec*(q-roll*r);
        roll+=sec*(p_rate+pitch*body_z);
        yaw+=sec*body_z;
        if(fits(norm2,92,101) && fits(roll0-roll,-.04f,.04f)
           && fits(pitch0-pitch,-.04f,.04f)) {
            float weight=sec*.25f;
            roll+=weight*(roll0-roll);
            pitch+=weight*(pitch0-pitch);
        }
    }
    if(!fits(roll,-.25f,.25f) || !fits(pitch,-.25f,.25f) || !fits(yaw,-.25f,.25f))
        return S_BAD;
    float reference=state->baseline?state->p0:p->pa;
    if(!fits(reference,30000,110000)) return S_BAD;
    /* Local pressure slope at reference using the ideal-gas scale height.
       Hold reference temperature constant for this short lab run. */
    float h=(reference-p->pa)*(8434.5f/reference);
    float up=pitch*ax-roll*ay-(1.0f-.5f*(roll*roll+pitch*pitch))*az-g;
    if(!fits(h,-6,6) || !fits(up,-12,12)) return S_BAD;
    state->rpy[0]=roll; state->rpy[1]=pitch; state->rpy[2]=yaw;
    state->prev_us=imu->us; state->aligned=true;
    state->baseline=true; state->p0=reference;
    for(unsigned j=0;j<3;j++) {
        out->rate[j]=imu->w[j];
        out->horizon[j]=state->rpy[j];
    }
    out->stamp_us=imu->us;
    out->alt_stamp_us=p->us;
    out->alt=h;
    out->accel_up=up;
    return S_OK;
}
