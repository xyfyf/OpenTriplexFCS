/* SPDX-License-Identifier: GPL-3.0-or-later
 * Wall-time observation around an instrumented host callback. Its clock
 * never drives partition logic. No timing claim transfers to a target. */
#ifndef P11_HOST
#error Host only
#endif
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#include <time.h>
#else
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif
#include "stats11.h"
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef NDEBUG
#error Test assertions required
#endif
enum { MAX_SAMPLES=40000 };
static uint64_t start,samples[MAX_SAMPLES];
static unsigned count,open_sample;
static uint64_t stamp(void)
{
#ifdef _WIN32
    LARGE_INTEGER freq,now;
    assert(QueryPerformanceFrequency(&freq)&&freq.QuadPart>0);
    assert(QueryPerformanceCounter(&now)&&now.QuadPart>=0);
    uint64_t f=(uint64_t)freq.QuadPart,t=(uint64_t)now.QuadPart;
    return t/f*UINT64_C(1000000000)+(uint64_t)((double)(t%f)*1.e9/(double)f);
#else
    struct timespec t;
    assert(!clock_gettime(CLOCK_MONOTONIC,&t));
    return (uint64_t)t.tv_sec*UINT64_C(1000000000)+(uint64_t)t.tv_nsec;
#endif
}
void host_begin11(void)
{
    assert(!open_sample);
    open_sample=1;
    start=stamp();
}
void host_end11(void)
{
    uint64_t end=stamp();
    assert(open_sample&&count<MAX_SAMPLES&&end>=start);
    open_sample=0;
    samples[count++]=end-start;
}
static int compare(const void *a,const void *b)
{
    uint64_t x=*(const uint64_t *)a,y=*(const uint64_t *)b;
    return (x>y)-(x<y);
}
void host_report11(const char *name,unsigned fixture,unsigned frames)
{
    assert(!open_sample&&count&&count==frames);
    uint64_t total=0;
    unsigned over=0,peak=0;
    for(unsigned i=0;i<count;i++){
        total+=samples[i];
        if(samples[i]>=3500000u)over++;
        if(samples[i]>samples[peak])peak=i;
    }
    qsort(samples,count,sizeof samples[0],compare);
    printf("HOST_TIME case=%s fixture=%u frames=%u mean_ns=%" PRIu64 " median_ns=%" PRIu64
           " p99_ns=%" PRIu64 " peak_ns=%" PRIu64 " peak_frame=%u at_least_3500us=%u\n",
           name,fixture,count,total/count,samples[(count-1u)/2u],samples[(99u*count-1u)/100u],
           samples[count-1u],peak,over);
}
