/* SPDX-License-Identifier: GPL-3.0-or-later
 * Fault sources live in this test driver. The monitor sees samples only. */
#include "triplex10.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum Experiment {
    NOMINAL, MOVE, STEP, SLOW, BACKUPS, RANGE_ONLY, REPLAY, STUCK, STALE,
    WRONG_SOURCE, WITNESS_SHIFT, NO_ANCHOR, COHERENT, BLIND, DATUM, SMALL, TOTAL
};
static const char *const experiments[TOTAL]={
    "nominal","move","step","slow","backups","range","replay","frozen",
    "stale","alias","witness","no-anchor","coherent","blind","datum","small"
};
static T10Run rig;
static int usage(void)
{
    fputs("triplex_common {legacy|guarded} CASE [PAIR AMPLITUDE_M ONSET_FRAME]\n"
          "  CASE = nominal move step slow backups range replay frozen stale alias\n"
          "         witness no-anchor coherent blind datum small\n"
          "  optional parameters for step or slow: mask 3/5/6, 0.2..2 m in either sign,\n"
          "  onset 50..1000. CSV to stdout. Exit 3 marks a stopped experiment.\n",stderr);
    return 2;
}
static bool number(const char *s,double *v)
{
    char *end=NULL;
    errno=0;
    *v=strtod(s,&end);
    return end!=s&&!*end&&!errno&&isfinite(*v);
}

int main(int argc,char **argv)
{
    if(argc!=3&&argc!=6)return usage();
    bool guarded=!strcmp(argv[1],"guarded");
    if(!guarded&&strcmp(argv[1],"legacy"))return usage();
    unsigned id=0;
    while(id<TOTAL&&strcmp(experiments[id],argv[2]))id++;
    if(id==TOTAL)return usage();
    double amplitude=1.;
    unsigned mask=3,onset=200;
    if(argc==6){
        double a,b;
        if((id!=STEP&&id!=SLOW)||!number(argv[3],&a)||!number(argv[4],&amplitude)||
           !number(argv[5],&b)||(a!=3.&&a!=5.&&a!=6.)||fabs(amplitude)<.2||
           fabs(amplitude)>2.||floor(b)!=b||b<50.||b>1000.)return usage();
        mask=(unsigned)a;
        onset=(unsigned)b;
    }
    if(!t10_init(&rig))return 3;
    puts("frame,time_s,down_m,vdown_mps,reference_m,witness_delta_m,suspect_down_mask,"
         "shared_down_mask,authority,backup,action");
    unsigned alert=0,shared=0,result=0;
    double up=0.,down=0.;
    for(unsigned k=0;k<3000;k++){
        T10Input in={.frame=k};
        V11Pair pair=v11_instruments(k,rig.plant.body.p[2],rig.plant.body.v[2]);
        if(k>=onset){
            double dt=(double)(k-onset)*.005;
            double bias=amplitude;
            switch(id){
            case NOMINAL:break;
            case MOVE: case STUCK:
                in.request=(C10Target){{.65,-.25,k<1400?-.95:.45},.17};
                if(id==STUCK)pair.local_down_m.value=0.;
                break;
            case REPLAY: pair.local_down_m.frame--;break;
            case STALE: pair.doppler_down_mps.time_us-=1501u;break;
            case WRONG_SOURCE: pair.local_down_m.domain=pair.doppler_down_mps.domain;break;
            case WITNESS_SHIFT: pair.local_down_m.value+=1.;break;
            case RANGE_ONLY: in.height_check_bias=1.;in.backup_faults=3;break;
            default:
                if(id!=BACKUPS)in.backup_faults=3;
                if(id==NO_ANCHOR)mask=7;
                if(id==SLOW)bias*=fmin(1.,dt/8.);
                if(id==SMALL)bias=.025;
                if(id==COHERENT||id==BLIND||id==DATUM){
                    /* A common reference drift affecting all absolute heights
                     * and the rate witness can remain mutually consistent. */
                    mask=7;
                    double phase=fmin(1.,dt/10.);
                    bias=phase*phase*(3.-2.*phase);
                    pair.local_down_m.value+=bias;
                    double drift=.6*phase*(1.-phase);
                    pair.doppler_down_mps.value+=drift;
                    if(id==DATUM){
                        in.datum_shift[0]=bias;
                        in.datum_shift[1]=drift;
                        in.datum_shift[2]=dt<10.?.06*(1.-2.*phase):0.;
                        mask=0;
                    }
                    if(id==BLIND)for(unsigned j=0;j<3;j++)in.extra_rate_bias[j]=drift;
                }
                in.height_check_bias=bias;
                for(unsigned i=0;i<3;i++)if(mask&(1u<<i))in.extra_down_bias[i]=bias;
                break;
            }
        }
        result=guarded?t11_step(&rig,&in,&pair):t10_step(&rig,&in);
        const T10Record *r=&rig.last;
        if(!alert&&(r->suspect_down||r->vertical_fault))alert=k+1;
        if(result)break;
        if(r->conditioned_down)shared++;
        double z=rig.plant.body.p[2];
        up=fmax(up,-z);
        down=fmax(down,z);
        if(printf("%u,%.3f,%.9f,%.9f,%.9f,%.9f,%u,%u,%u,%u,%s\n",
            k,(double)(k+1u)*.005,z,rig.plant.body.v[2],r->independent_down,
            r->witness_residual,r->suspect_down,r->conditioned_down,r->authority,
            r->backup_ok,a10_status(r).action)<0)return 4;
    }
    if(fflush(stdout))return 4;
    fprintf(stderr,"CCF mode=%s case=%s frames=%u status=%u reason=%u first_alert=%d "
        "shared=%u backup=%u peak_up=%.8f peak_down=%.8f final_down=%.8f\n",
        argv[1],argv[2],rig.sink.committed,result,rig.last.vertical_fault,(int)alert-1,
        shared,rig.backup_ticks,up,down,rig.plant.body.p[2]);
    return result?3:0;
}
