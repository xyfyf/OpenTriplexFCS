#include "frame.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#define N(x) (sizeof(x)/sizeof((x)[0]))
static State8 base;
static Snapshot8 frame;
static void reject(Snapshot8 in,int rc)
{
    State8 s=base;
    Report8 r;
    assert(t6_frame(&s,&in,&r)==rc);
    assert(memcmp(&s,&base,sizeof(s))==0);
}
int main(void)
{
    base.profile=610;
    frame.valid=1; frame.cs=1;
    for(unsigned j=0;j<6;j++){
        base.prior[j]=3558.;
        frame.cap[j]=9000;
    }
    Snapshot8 x=frame;
    x.valid=0; reject(x,T6_INPUT);
    x=frame; x.rates[1]=NAN; reject(x,T6_INPUT);
    x=frame; x.sn=1; reject(x,T6_INPUT);
    x=frame; x.seq=1; reject(x,T6_SEQUENCE);
    x=frame; x.stamp_us=1; reject(x,T6_SEQUENCE);
    x=frame; x.isolated=4; reject(x,T6_EPOCH);
    x=frame; x.epoch=1; reject(x,T6_EPOCH);
    x=frame; x.epoch=1; x.isolated=5; reject(x,T6_EPOCH);
    x=frame; x.cap[0]=0; reject(x,T6_BOUNDS);
    x=frame; x.cap[2]=1000; reject(x,T6_BOUNDS);
    x=frame; x.cap[4]=INFINITY; reject(x,T6_BOUNDS);
    for(unsigned j=0;j<6;j++){
        x=frame; x.epoch=1; x.isolated=1u<<j; x.cap[j]=0;
        State8 s=base;
        Report8 r;
        assert(t6_frame(&s,&x,&r)==0);
        assert(s.isolated==x.isolated && r.proposal[j]==0 && r.unmet);
        assert(check8(&base,&x,&r));
        r.epoch=0; assert(!check8(&base,&x,&r));
        r.epoch=1; r.proposal[j]=1; assert(!check8(&base,&x,&r));
        r.proposal[j]=0; r.proposal[(j+1)%6]=8000; assert(!check8(&base,&x,&r));
        assert(t6_frame(&s,&x,&r)==T6_SEQUENCE);
        x.seq=1; x.now_us=5000; x.stamp_us=5000;
        x.isolated=0;
        assert(t6_frame(&s,&x,&r)==T6_EPOCH);
    }
    State8 sim=base;
    Report8 result;
    assert(t6_frame(&sim,&frame,&result)==0);
    assert(check8(&base,&frame,&result));
    result.proposal[0]+=1.; /* within all physical bounds, wrong optimum */
    assert(!check8(&base,&frame,&result));
    base.next=2; x=frame; x.seq=2; x.now_us=10000; reject(x,T6_SEQUENCE);
    base.next=0;
    base.profile=604; reject(frame,T6_INPUT);
    puts("C++ frame rejection, isolation, epoch, monitor checks passed");
    return 0;
}

