/* SPDX-License-Identifier: GPL-3.0-or-later
 * Host-only comparison. The observer receives no injected fault identifiers.
 * Same closed-loop subject and coherent drift as triplex_common guarded datum. */
#include "triplex10.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum PadTrial {
    STILL, MANEUVER, DATUM, DATUM_MOVE, COUPLED, PAD_ONLY, RANGE, PRESSURE, FLOOR,
    DENSITY, FLOW, STALE, MISS, ALIAS, BROKEN, CRC, EDGE, RATE, ALL
};
static const char *const names[ALL]={
    "still","move","datum","datum-move","coupled","pad-only","range","pressure",
    "floor","density","flow","stale","missing","alias","broken","crc","edge","rate"
};
static T10Run run;
static Z11Input queue;
static bool parse(const char *arg,double *out,double lo,double hi)
{
    char *end=NULL;
    errno=0;
    double v=strtod(arg,&end);
    if(end==arg||*end||errno||!isfinite(v)||v<lo||v>hi)return false;
    *out=v;
    return true;
}
static int usage(void)
{
    fputs("triplex_pad {baseline|monitor|locked} CASE [amplitude_m duration_s onset_frame]\n"
          "CASE = still move datum datum-move coupled pad-only range pressure floor density\n"
          "       flow stale missing alias broken crc edge rate\n"
          "The last three arguments are restricted to drift experiments.\n",stderr);
    return 2;
}
static bool produce(unsigned k,unsigned trial,bool hit,double offset)
{
    const O10Truth *x=&run.plant.body;
    const double *q=x->q;
    double tilt=1.-2.*(q[1]*q[1]+q[2]*q[2]);
    double slant=(3.-x->p[2]-offset)/tilt;
    double elevation=3.-x->p[2]-offset;
    double pressure=101325.-1.225*9.80665*elevation;
    unsigned frame=k;
    if(hit){
        if(trial==RANGE)slant-=.12;
        if(trial==FLOOR)slant-=fmin(.12,.00015*(double)(k-200u));
        if(trial==PRESSURE)pressure+=2.;
        if(trial==DENSITY)pressure=101325.-1.1*9.80665*elevation;
        if(trial==FLOW)pressure+=.9*sin(.013*(double)k);
        if(trial==STALE)frame-=Z11_CYCLE;
    }
    if(!(slant>.25&&slant<10.&&pressure>90000.&&pressure<110000.&&tilt>.5&&tilt<1.01))
        return false;
    /* Bounded synthetic modulation, unrelated periods and quantization. */
    slant+=.0017*sin(.157*(double)k);
    pressure+=.075*cos(.075*(double)k);
    if(!z11_pack(Z11_RANGE,frame,(uint32_t)round(1000.*slant),
                 (uint32_t)round(1000000.*tilt),&queue.range)||
       !z11_pack(Z11_PRESSURE,k,(uint32_t)round(100.*pressure),10132500u,&queue.pressure))
        return false;
    if(hit){
        if(trial==MISS)queue.range.count=0;
        if(trial==ALIAS)queue.pressure=queue.range;
        if(trial==BROKEN)queue.pressure.count--;
        if(trial==CRC)queue.range.data[10]^=1;
    }
    return true;
}
int main(int argc,char **argv)
{
    if(argc!=3&&argc!=6)return usage();
    unsigned mode=0,id=0;
    if(!strcmp(argv[1],"monitor"))mode=Z11_MONITOR;
    else if(!strcmp(argv[1],"locked"))mode=Z11_LOCK;
    else if(strcmp(argv[1],"baseline"))return usage();
    while(id<ALL&&strcmp(argv[2],names[id]))id++;
    if(id==ALL)return usage();
    double amplitude=1.,duration=10.,start=200.;
    if(argc==6&&((id!=DATUM&&id!=DATUM_MOVE&&id!=COUPLED&&id!=PAD_ONLY)||
       !parse(argv[3],&amplitude,-1.3,1.3)||fabs(amplitude)<.02||
       !parse(argv[4],&duration,3.,11.)||!parse(argv[5],&start,100.,600.)||
       start!=floor(start)))return usage();
    unsigned onset=(unsigned)start;
    if(!t10_init(&run))return 4;
    puts("frame,down_m,reference_m,pad_m,pad_rate,raw_range_m,raw_pressure_m,gap_m,"
         "residual_m,conflict,locked,pairs,target_down_m,action");
    double peak=0.,dev=0.,final=0.,post=0.;
    unsigned status=0;
    for(unsigned k=0;k<3000;k++){
        T10Input in={.frame=k,.backup_faults=3};
        const O10Truth *x=&run.plant.body;
        V11Pair w=v11_instruments(k,x->p[2],x->v[2]);
        Z11Input sample={.surveyed=true};
        bool hit=k>=onset;
        double offset=0.;
        if(hit){
            const double t=.005*(double)(k-onset);
            double u=fmin(1.,t/duration);
            double drift=amplitude*u*u*(3.-2.*u);
            if(id==MANEUVER||id==DATUM_MOVE)
                in.request=(C10Target){{.65,-.25,k<1400?-.65:.25},.17};
            if(id==DATUM||id==DATUM_MOVE||id==COUPLED){
                double rate=amplitude*6.*u*(1.-u)/duration;
                double accel=t<duration?amplitude*6.*(1.-2.*u)/(duration*duration):0.;
                in.datum_shift[0]=in.height_check_bias=drift;
                in.datum_shift[1]=rate;
                in.datum_shift[2]=accel;
                w.local_down_m.value+=drift;
                w.doppler_down_mps.value+=rate;
            }
            if(id==PAD_ONLY||id==COUPLED)offset=drift;
            if(id==EDGE)sample.surveyed=false;
            if(id==RATE)in.request.p[2]=-1.3;
        }
        if(!(k%Z11_CYCLE)&&!produce(k,id,hit,offset))return 4;
        if(k%Z11_CYCLE==1)sample.range=queue.range;
        if(k%Z11_CYCLE==Z11_DELAY)sample.pressure=queue.pressure;
        unsigned before=run.sink.committed;
        status=mode?t11_pad_step(&run,&in,&w,&sample,mode):t11_step(&run,&in,&w);
        if(status){
            if(run.sink.committed!=before)return 4;
            break;
        }
        const Z11Observer *s=&run.pad;
        const T10Record *r=&run.last;
        double z=run.plant.body.p[2];
        peak=fmax(peak,fabs(z));
        final=z-in.request.p[2];
        dev=fmax(dev,fabs(final));
        if(k>=2600)post=fmax(post,fabs(final));
        if(printf("%u,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%u,%u,%u,%.9f,%s\n",
           k,z,r->independent_down,s->position,s->speed,s->range_m,s->pressure_m,s->gap_m,
           s->residual_m,r->pad_conflict,r->pad_lock,s->pairs,in.request.p[2],
           a10_status(r).action)<0)return 4;
    }
    if(fflush(stdout))return 4;
    fprintf(stderr,"PAD mode=%s case=%s amplitude=%.6f duration=%.6f onset=%u frames=%u "
            "status=%u cause=%u flag=%d pairs=%u peak_m=%.9f max_error_m=%.9f "
            "final_error_m=%.9f tail400_m=%.9f\n",argv[1],argv[2],amplitude,duration,onset,
            run.sink.committed,status,run.last.pad_fault,(int)run.pad.first_plus_one-1,
            run.pad.pairs,peak,dev,final,run.sink.committed==3000?post:-1.);
    return status?3:0;
}
