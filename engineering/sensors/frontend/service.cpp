#include "bus.h"

/* One owner, synchronous access. No dynamic memory, no blocking conversion
   waits in the frame, no automatically reinitializing in-flight sensors. */
static SResult outcome(Frontend *f,SResult code)
{
    f->last_status=code;
    f->counts[code]++;
    if(code==S_OK) { f->accepted++; f->consecutive_bad=0; }
    else if(f->consecutive_bad<UINT32_MAX) f->consecutive_bad++;
    return code;
}

SResult frontend_init(Frontend *f,const SensorBus *b,const ImuCal *cal,uint8_t addr)
{
    if(!f || !b || !cal || !b->spi || !b->i2c || !b->sleep_us) return S_CONFIG;
    ImuCal copy=*cal;
    for(size_t i=0;i<sizeof *f;i++) ((unsigned char *)f)[i]=0;
    if(!cal_valid(&copy)) return outcome(f,S_CONFIG);
    f->cal=copy;
    f->imu_status=icm_init(b);
    if(f->imu_status!=S_OK) return outcome(f,f->imu_status);
    f->air_status=bmp_init(&f->bmp,b,addr);
    if(f->air_status!=S_OK) return outcome(f,f->air_status);
    f->initialized=true;
    return S_OK;
}

static SResult pressure_step(Frontend *f,const SensorBus *b,uint32_t now)
{
    if(f->bmp.busy) {
        Pressure p;
        SResult result=bmp_read(&f->bmp,b,now,&p);
        if(result==S_OK) { f->air=p; f->has_air=true; }
        if(result!=S_WAIT) return result;
    }
    if(!f->bmp.busy && (!f->has_air || now-f->bmp.since>=20000u)) {
        SResult s=bmp_trigger(&f->bmp,b,now);
        return s==S_OK?S_WAIT:s;
    }
    return S_WAIT;
}

SResult frontend_step(Frontend *f,const SensorBus *b,uint32_t now,Sample *out)
{
    if(!f->initialized) return outcome(f,S_CONFIG);
    f->imu_status=S_WAIT;
    f->air_status=S_WAIT;
    if(f->next_check==0) {
        SResult cfg=icm_config_check(b);
        if(cfg!=S_OK) {
            f->imu_status=cfg;
            if(cfg==S_CONFIG) f->initialized=false;
            return outcome(f,cfg);
        }
        f->next_check=40;
    }
    f->next_check--;
    f->air_status=pressure_step(f,b,now);
    if(f->air_status==S_CONFIG) f->initialized=false;
    ImuData raw;
    f->imu_status=icm_read(b,now,&raw);
    if(f->imu_status==S_CONFIG) f->initialized=false;
    if(f->imu_status!=S_OK) return outcome(f,f->imu_status);
    f->imu_status=cal_apply(&f->cal,&raw,&f->imu);
    if(f->imu_status!=S_OK) return outcome(f,f->imu_status);
    if(f->air_status!=S_OK && f->air_status!=S_WAIT) return outcome(f,f->air_status);
    if(!f->has_air) return outcome(f,S_WAIT);
    return outcome(f,hover_observe(&f->filter,&f->imu,&f->air,out));
}

uint32_t gather_snapshot(Frontend f[SOURCES],const SensorBus bus[SOURCES],Snapshot *s)
{
    uint32_t mask=0;
    for(unsigned i=0;i<SOURCES;i++) {
        Sample candidate;
        if(frontend_step(&f[i],&bus[i],s->time_us,&candidate)==S_OK) {
            s->channel[i]=candidate;
            mask|=1u<<i;
        } else {
            /* Stale memory must not look like a fresh sample. */
            s->channel[i].stamp_us=s->time_us-100000u;
            s->channel[i].alt_stamp_us=s->time_us-100000u;
        }
    }
    s->available=mask;
    return mask;
}
