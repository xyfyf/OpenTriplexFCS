/* SPDX-License-Identifier: GPL-3.0-or-later
 * Run the integrated host model under a deterministic virtual clock.
 * --profile measures unpaced host execution per slot, never target WCET. */
#if !defined(_WIN32)
#define _POSIX_C_SOURCE 200809L
#endif
#include "stage11.h"
#include "cyclic10.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif
typedef struct { uint64_t planned, baseline, virtual_us; bool profile; } Clock;
static Clock clock_state;
static S11Trial trial;
static uint64_t now(void)
{
#ifdef _WIN32
    LARGE_INTEGER counter,frequency;
    if(!QueryPerformanceFrequency(&frequency)||!QueryPerformanceCounter(&counter)
       ||frequency.QuadPart<=0||counter.QuadPart<0)return UINT64_MAX;
    uint64_t value=(uint64_t)counter.QuadPart,hz=(uint64_t)frequency.QuadPart;
    return value/hz*1000000u+(value%hz)*1000000u/hz;
#else
    struct timespec stamp;
    if(clock_gettime(CLOCK_MONOTONIC,&stamp)!=0)return UINT64_MAX;
    return (uint64_t)stamp.tv_sec*1000000u+(uint64_t)stamp.tv_nsec/1000u;
#endif
}
static uint64_t read_time(void *context)
{
    const auto *c=static_cast<const Clock *>(context);
    if(!c->profile)return c->planned+c->virtual_us;
    uint64_t value=now();
    if(value==UINT64_MAX||value<c->baseline)return UINT64_MAX;
    return c->planned+(value-c->baseline);
}
static int compute(unsigned k)
{
    const T10Run *live=s11_current(&trial);
    T10Input u={.frame=k};
    if(k>=40u)u.request=C10Target{{.3,-.2,-.4},.04};
    if(k>=80u&&k<100u)u.disturbance[0]=120.;
    if(k==160u)u.sensor_fault[0]=O10_IMU_IO;
    V11Pair w=v11_instruments(k,live->plant.body.p[2],live->plant.body.v[2]);
    int status=s11_prepare(&trial,&u,&w)?0:1;
    clock_state.virtual_us+=1200;
    return status;
}
static int health(void)
{
    const T10Run *s=s11_pending(&trial);
    return !s||!s->started||s->terminal||s->count!=s->sink.committed||
           s->vertical.next!=s->count||s->last.endpoint_mask!=63u;
}
static int sample_health(unsigned k)
{
    clock_state.virtual_us+=80;
    return k%4u==3u?health():1;
}
static int validate_major(unsigned k)
{
    clock_state.virtual_us+=100;
    return k%20u==19u?health():1;
}
int main(int argc,char **argv)
{
    if(argc>2||(argc==2&&strcmp(argv[1],"--profile")))return 2;
    clock_state.profile=argc==2;
    Cy10 s;
    cy10_reset(&s);
    if(!cy10_bind(&s,sample_health,validate_major))return 3;
    if(!s11_start(&trial,1,610))return 3;
    for(unsigned k=0;k<1000;k++){
        clock_state.planned=(uint64_t)k*5000u;
        clock_state.virtual_us=0;
        clock_state.baseline=clock_state.profile?now():0;
        if(clock_state.baseline==UINT64_MAX)return 4;
        unsigned reason=cy10_run(&s,k,clock_state.planned,read_time,&clock_state,compute);
        if(reason||!s11_commit(&trial,1,k)){
            s11_abort(&trial);
            fprintf(stderr,"STOP frame=%u reason=%u\n",k,reason);
            return 5;
        }
    }
    printf("clock=%s frames=%u major=%u svc20=%u svc100=%u peak_us=%" PRIu64 "\n",
           clock_state.profile?"host-unpaced":"virtual",s.next,s.major_count,s.service20_count,
           s.service100_count,(uint64_t)s.peak_us);
    if(s.next!=1000||s.major_count!=50||s.service20_count!=250||s.service100_count!=50)return 6;
    const T10Run *live=s11_current(&trial);
    return !live||live->sink.committed!=1000u||live->backup_ticks!=0u||
           live->peak_lanes_missing!=1u||live->plant.body.p[2]>-.1||
           live->plant.body.p[2]<-1.;
}
