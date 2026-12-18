/* SPDX-License-Identifier: GPL-3.0-or-later
 * Standalone deterministic console exercise. No IO other than stdout/stderr. */
#include "triplex10.h"
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <math.h>
#include <string.h>
static T10Run rig;

static int usage(void)
{
    fputs("triplex_sil SCENARIO [N_m E_m D_m yaw_rad] [--restart PLAN P1 P2 P3]\n"
          "  track | spi | gnss | pair | bias | common | endpoint | loss0 ... loss5\n"
          "  targets are optional and apply to track only. Absolute NED within +/-5 m.\n"
          "  PLAN is 1 or 2. Each RAM lane: old | short | pending | tried | confirmed | empty\n"
          "  stdout: CSV after each accepted 5 ms step. stderr: run summary.\n"
          "  exit 0: horizon reached. 2: usage. 3: simulation stopped. 4: output error.\n",stderr);
    return 2;
}
static int parse(const char *s, double *v)
{
    char *end=NULL;
    errno=0;
    *v=strtod(s,&end);
    return end!=s && *end=='\0' && !errno && isfinite(*v);
}
/* Construct a synthetic record history, then drop all volatile state. */
static int history(L10Store *store,const char *name)
{
    if(!strcmp(name,"empty"))return 0;
    L10Boot boot={0};
    if(!l10_factory(store,&boot))return 3;
    if(!strcmp(name,"old"))return 0;
    L10Config update=l10_default();
    update.revision=2u;
    if(!strcmp(name,"short"))
        return l10_stage(store,&boot,&update,L10_SLOT_BYTES-1u)?3:0;
    if(strcmp(name,"pending")&&strcmp(name,"tried")&&strcmp(name,"confirmed"))return 2;
    if(!l10_stage(store,&boot,&update,L10_SLOT_BYTES))return 3;
    if(!strcmp(name,"pending"))return 0;
    if(!l10_boot(store,&boot)||!boot.trial)return 3;
    if(!strcmp(name,"tried"))return 0;
    return l10_accept(store,&boot)?0:3;
}
static int restart(char *const args[])
{
    if(strcmp(args[0],"--restart")||(strcmp(args[1],"1")&&strcmp(args[1],"2")))return usage();
    const unsigned plan=!strcmp(args[1],"1")?1u:2u;
    L10Triplex stores={0};
    for(unsigned i=0;i<L10_LANES;i++){
        int result=history(&stores.lane[i],args[2u+i]);
        if(result==2)return usage();
        if(result){fputs("RAM setup failed\n",stderr);return result;}
    }
    L10Review r;
    bool ready=t10_init_from_stores(&rig,&stores,plan,&r);
    if(fprintf(stderr,"RESTART plan=%u selected=%u,%u,%u unavailable=%u trial=%u "
               "mismatch=%u ready=%u committed=%u\n",plan,
               (unsigned)r.revision[0],(unsigned)r.revision[1],(unsigned)r.revision[2],
               r.unavailable,r.trial,r.mismatch,(unsigned)ready,rig.sink.committed)<0)return 4;
    return ready?0:3;
}
int main(int argc,char **argv)
{
    const bool with_stores=argc==7||argc==11;
    if(with_stores)argc-=5;
    if(argc!=2 && argc!=6)return usage();
    const char *id=argv[1];
    const char *const kinds[]={"track","spi","gnss","pair","bias","common","endpoint",
                               "loss0","loss1","loss2","loss3","loss4","loss5"};
    unsigned mode=0;
    while(mode<13u && strcmp(id,kinds[mode]))mode++;
    if(mode>=13u || (argc==6 && mode!=0))return usage();
    C10Target goal={{1.,-.65,-.8},.16};
    if(argc==6){
        for(unsigned k=0;k<3;k++)
            if(!parse(argv[2+k],&goal.p[k])||fabs(goal.p[k])>5)return usage();
        if(!parse(argv[5],&goal.yaw)||fabs(goal.yaw)>6.283185307179586)return usage();
    }
    if(with_stores){
        int result=restart(argv+argc);
        if(result)return result;
    }else if(!t10_init(&rig)){fputs("Startup validation failed\n",stderr);return 3;}
    puts("frame,time_s,n_m,e_m,down_m,vdown_mps,qw,qx,qy,qz,eligible,votes,selected,backup_available,"
         "substituted_height,epoch,isolated,unmet,lo_N,li_N,lt_N,ro_N,ri_N,rt_N,source,action");
    double peak_down=0,peak_up=0;
    for(unsigned k=0;k<3000;k++){
        T10Input u={.frame=k};
        if(k>=200){
            switch(mode){
            case 0: u.request=goal; break;
            case 1: if(k==200)u.sensor_fault[1]=O10_IMU_IO; break;
            case 2: if(k<800)for(unsigned j=0;j<3;j++)u.sensor_fault[j]=O10_GNSS_GAP; break;
            case 3: if(k<260)u.corrupt_command_mask=3; break;
            case 4: case 5:
                u.position_bias_mask=3;u.height_check_bias=1.;
                if(mode==5)u.backup_faults=3;
                break;
            case 6: u.endpoint_fault=E10_SPLIT;break;
            default: u.failed_propulsors=1u<<(mode-7u);break;
            }
        }
        unsigned status=t10_step(&rig,&u);
        const T10Record *r=&rig.last;
        if(status){
            fprintf(stderr,"STOP case=%s frame=%u status=%u endpoint=%u committed=%u\n",
                    id,k,status,r->endpoint_reason,rig.sink.committed);
            return 3;
        }
        const O10Truth *x=&rig.plant.body;
        peak_down=fmax(peak_down,x->p[2]);peak_up=fmax(peak_up,-x->p[2]);
        if(printf("%u,%.3f,%.8f,%.8f,%.8f,%.8f,%.9f,%.9f,%.9f,%.9f,%u,%u,%u,%u,%u,%u,%u,%u",
                  k,.005*(double)(k+1u),x->p[0],x->p[1],x->p[2],x->v[2],x->q[0],x->q[1],x->q[2],x->q[3],
                  r->primary_ok,r->authority,r->selected,r->backup_ok,r->height_substituted,
                  r->permitted_epoch,r->isolated,r->unmet)<0)return 4;
        for(unsigned j=0;j<6;j++)if(printf(",%.8f",r->delivered[j])<0)return 4;
        A10Panel panel=a10_status(r);
        if(printf(",%s,%s\n",panel.source,panel.action)<0)return 4;
    }
    if(fflush(stdout)!=0)return 4;
    fprintf(stderr,"SIL case=%s frames=%u backup=%u unmet=%u peak_down=%.6f peak_up=%.6f final_down=%.6f\n",
            id,rig.sink.committed,rig.backup_ticks,rig.limited_ticks,peak_down,peak_up,rig.plant.body.p[2]);
    return 0;
}
