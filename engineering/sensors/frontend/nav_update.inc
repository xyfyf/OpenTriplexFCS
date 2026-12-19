/* Included in nav15.cpp so the error model and update equations share one
   private type and do not export matrix details at the API boundary. */
static bool observation(Nav15 *s,const NavInput *in,unsigned i)
{
    uint32_t ts=i==0?in->baro.us:(i==1?in->mag.us:in->gps.local_us);
    /* Samples must be time-aligned by the caller. Never replay held values. */
    if(ts!=s->now || (s->accepted[i] && ts==s->seen[i])) return false;
    Observation z={};
    if(i==0) {
        if(!fits(in->baro.pa,30000,110000)) return false;
        z.n=1; z.h[0][2]=1; z.var[0]=.25f;
        z.res[0]=(in->baro.pa-s->ref.p0)*(8434.5f/s->ref.p0)-s->p[2];
    } else if(i==1) {
        float r[3][3],field[3]={},cross[3][3];
        rotation(s->q,r);
        for(unsigned j=0;j<3;j++)
            for(unsigned k=0;k<3;k++) field[j]+=r[k][j]*s->ref.field[k];
        skew(field,cross);
        z.n=3;
        for(unsigned j=0;j<3;j++) {
            z.var[j]=.25f;
            z.res[j]=in->mag.ut[j]-field[j];
            for(unsigned k=0;k<3;k++) z.h[j][ROT_ERR+k]=cross[j][k];
        }
    } else {
        const NavPvt *g=&in->gps;
        if((g->fix!=3 && g->fix!=4) || g->sv<6 || g->hacc_mm>3000 ||
           g->vacc_mm>5000 || g->tow_ms>=604800000u) return false;
        if(s->accepted[2]) {
            uint32_t step=(g->tow_ms+604800000u-s->last_tow)%604800000u;
            if(!step || step>302400000u) return false;
        }
        int64_t dn=(int64_t)g->lat_e7-s->ref.lat0;
        int64_t de=(int64_t)g->lon_e7-s->ref.lon0;
        int64_t dd=(int64_t)s->ref.alt0_mm-g->msl_mm;
        if(dn>500000 || dn< -500000 || de>500000 || de< -500000 ||
           dd>5000000 || dd< -5000000) return false;
        float local[3]={(float)(int32_t)dn*.011131949f,
            (float)(int32_t)de*.011131949f*s->ref.cos_lat,(float)(int32_t)dd*.001f};
        z.n=6;
        for(unsigned j=0;j<3;j++) {
            float sigma=(float)(j==2?g->vacc_mm:g->hacc_mm)*.001f;
            if(sigma<.30f) sigma=.30f;
            z.res[j]=local[j]-s->p[j]; z.var[j]=sigma*sigma;
            z.res[j+3]=(float)g->vel_mm_s[j]*.001f-s->v[j]; z.var[j+3]=.01f;
            z.h[j][j]=1; z.h[j+3][j+3]=1;
        }
    }
    if(!correct(s,&z)) return false;
    s->seen[i]=ts;
    if(i==2) s->last_tow=in->gps.tow_ms;
    return true;
}
bool nav15_step(Nav15 *s,const NavInput *in)
{
    if(!s->started || s->failed) return false;
    s->fresh=0;
    if(!predict(s,&in->imu)) { s->failed=true; return false; }
    for(unsigned i=0;i<3;i++) {
        unsigned mask=1u<<i;
        if((in->valid&mask)==0u) continue;
        if(observation(s,in,i)) {
            s->fresh|=mask;
            if(s->accepted[i]<UINT32_MAX) s->accepted[i]++;
        } else if(s->rejected[i]<UINT32_MAX) s->rejected[i]++;
        if(s->failed || !healthy(s)) { s->failed=true; s->fresh=0; return false; }
    }
    return true;
}
