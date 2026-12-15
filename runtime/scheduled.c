/* SPDX-License-Identifier: GPL-3.0-or-later
 * Run the integrated host model under a deterministic virtual clock.
 * --profile measures unpaced host execution per slot, never target WCET. */
#if !defined(_WIN32)
#define _POSIX_C_SOURCE 200809L
#endif
#include "triplex10.h"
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
    const Clock *c=context;
    if(!c->profile)return c->planned+c->virtual_us;
    uint64_t value=now();
    if(value==UINT64_MAX||value<c->baseline)return UINT64_MAX;
    return c->planned+(value-c->baseline);
}
static int compute(unsigned k)
{
    int status=t10_tick(k);
    clock_state.virtual_us+=1200;
    return status;
}
static int sample_health(unsigned k)
{
    clock_state.virtual_us+=80;
    return k%4u==3u?t10_report():1;
}
static int validate_major(unsigned k)
{
    clock_state.virtual_us+=100;
    return k%20u==19u?t10_report():1;
}
int main(int argc,char **argv)
{
    if(argc>2||(argc==2&&strcmp(argv[1],"--profile")))return 2;
    clock_state.profile=argc==2;
    Cy10 s;
    cy10_reset(&s);
    if(!cy10_bind(&s,sample_health,validate_major))return 3;
    t10_reset();
    for(unsigned k=0;k<1000;k++){
        clock_state.planned=(uint64_t)k*5000u;
        clock_state.virtual_us=0;
        clock_state.baseline=clock_state.profile?now():0;
        if(clock_state.baseline==UINT64_MAX)return 4;
        unsigned reason=cy10_run(&s,k,clock_state.planned,read_time,&clock_state,compute);
        if(reason){
            fprintf(stderr,"STOP frame=%u reason=%u\n",k,reason);
            return 5;
        }
    }
    printf("clock=%s frames=%u major=%u svc20=%u svc100=%u peak_us=%" PRIu64 "\n",
           clock_state.profile?"host-unpaced":"virtual",s.next,s.major_count,s.service20_count,
           s.service100_count,(uint64_t)s.peak_us);
    if(s.next!=1000||s.major_count!=50||s.service20_count!=250||s.service100_count!=50)return 6;
    return t10_report();
}
