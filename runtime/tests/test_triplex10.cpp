/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "triplex10.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef NDEBUG
#error Test assertions required
#endif

static T10Run run;
static double norm(const double p[3])
{
    return sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]);
}
static void start(void)
{
    assert(t10_init(&run));
    assert(run.sink.committed==0 && run.allocator.next==0);
}
static void advance(const T10Input *in)
{
    unsigned code=t10_step(&run,in);
    if(code!=T10_OK)fprintf(stderr,"run ended, status %u frame %u lanes %u backups %u\n",
        code,in->frame,run.last.primary_ok,run.last.backup_ok);
    assert(code==T10_OK);
    assert(run.sink.committed==in->frame+1&&run.allocator.next==run.sink.committed);
    assert(run.sink.accepted_mask==63u && run.last.endpoint_mask==63u);
    assert(run.last.selected<5 && (run.last.authority&(1u<<run.last.selected)));
    for(unsigned j=0;j<6;j++)assert(inside8(run.last.delivered[j],0,10000));
}
static void reject(const T10Input *in,unsigned expected)
{
    T10Plant before=run.plant;
    E10State sink=run.sink;
    State8 history=run.allocator;
    C10State laws[3];
    memcpy(laws,run.laws,sizeof laws);
    unsigned n=run.count;
    assert(t10_step(&run,in)==expected);
    assert(t10_step(&run,in)==expected);
    if(expected==T10_OUTPUT)assert(run.last.endpoint_reason!=E10_OK && !run.last.endpoint_mask);
    assert(run.terminal==expected&&run.count==n+1);
    assert(!memcmp(&run.plant,&before,sizeof before));
    assert(!memcmp(&run.allocator,&history,sizeof history));
    assert(!memcmp(laws,run.laws,sizeof laws));
    assert(!memcmp(&run.sink,&sink,sizeof sink));
}
static void reference_and_failure(void)
{
    start();
    T10Input in={};
    for(unsigned k=0;k<3000;k++){
        in.frame=k;
        if(k==200)in.request=C10Target{{1.,-.65,-.8},.16};
        in.sensor_fault[0]=(k==310)?O10_IMU_IO:O10_NORMAL;
        in.corrupt_command_mask=(k>=600&&k<620)?1u:0u;
        in.position_bias_mask=(k>=900&&k<960)?4u:0u;
        in.disturbance[1]=(k>=1300&&k<1350)?900.:0.;
        advance(&in);
        if(k==310||k==328||k==600||k==619)assert(run.last.authority==6);
        if(k==910)assert(run.last.authority==3);
#if defined(OT_RATE_PID) && OT_RATE_PID
        if(k==620||k==311){
            assert(run.laws[0].rate.frame==k);
            for(unsigned j=0;j<3;++j)assert(run.laws[0].rate.d[j]==0.);
        }
        if(k==638)assert(run.last.authority==6);
        if(k==639)assert(run.last.authority==7);
#endif
        if(k==360||k==800||k==1010)assert(run.last.authority==7);
    }
    double delta[3];
    for(unsigned i=0;i<3;i++)delta[i]=run.plant.body.p[i]-in.request.p[i];
    double *q=run.plant.body.q;
    double yaw=atan2(2*(q[0]*q[3]+q[1]*q[2]),1.-2*(q[2]*q[2]+q[3]*q[3]));
    printf("Tracking 3000 frames: final error %.6f m, yaw error %.6f rad, backup frames %u\n",
           norm(delta),fabs(yaw-in.request.yaw),run.backup_ticks);
    assert(run.count==3000&&run.wraps==2936&&run.backup_ticks==0);
    assert(norm(delta)<.2 && fabs(yaw-in.request.yaw)<.04);
}
static void backup_transfer(void)
{
    for(unsigned scenario=0;scenario<3;scenario++){
        start();
        double peak=0;
        for(unsigned k=0;k<1600;k++){
            T10Input in={.frame=k};
            if(k<400)in.request=C10Target{{.15,-.15,-.25},.02};
            if(k>=400&&k<470){
                if(scenario==0)in.position_bias_mask=3;
                if(scenario==1)in.corrupt_command_mask=6;
                if(scenario==2)in.sensor_fault[0]=in.sensor_fault[2]=O10_IMU_IO;
            }
            advance(&in);
            if(k>=400)assert(run.last.authority==24);
            peak=fmax(peak,norm(run.plant.body.p));
        }
        printf("Backup scenario %u: transfer at 400, latched %u, peak %.6f m, final %.6f m\n",
               scenario,run.backup_ticks,peak,norm(run.plant.body.p));
        assert(run.backup_ticks==1200 && peak<1 && norm(run.plant.body.p)<.25);
    }
}
#if T10_TRACK_PUBLICATION
static void publication(void)
{
    const double slew[4]={100.,650.,650.,40.};
    start();
    unsigned switches=0;
    for(unsigned k=0;k<500;k++){
        T10Record prev=run.last;
        T10Input in={.frame=k};
        if(k>=40)in.request=C10Target{{1.,-.65,-.8},.16};
        advance(&in);
        assert(run.last.selected<3);
        if(!k)continue;
        if(prev.selected!=run.last.selected)switches++;
        for(unsigned i=0;i<4;++i)
            assert(fabs(run.last.request[i]-prev.request[i])<=slew[i]+1.e-8);
        for(unsigned i=0;i<6;++i)
            assert(fabs(run.last.delivered[i]-prev.delivered[i])<=1200.00000001);
    }
    assert(switches>0);
    for(unsigned again=0;again<2;++again){
        start();
        for(unsigned k=0;k<=70;++k){
            T10Input in={.frame=k};
            if(k==50)in.extra_rate_bias[0]=.4;
            if(again&&k==51)in.sensor_fault[1]=O10_IMU_IO;
            advance(&in);
            if(k==50)assert(run.last.authority==6u&&run.quarantined==1u);
            if(again&&k>=51)assert(run.last.authority==24u&&run.backup_latched);
            if(!again&&k>50&&k<70)assert(run.last.authority==6u&&run.good[0]==k-50u);
            if(!again&&k==70)assert(run.last.authority==7u&&!run.quarantined);
        }
    }
}
#endif
static void rejection_matrix(void)
{
    for(unsigned n=0;n<18;n++){
        start();
        for(unsigned k=0;k<8;k++){
            const T10Input sample{.frame=k};
            advance(&sample);
        }
        T10Input in={.frame=8};
        unsigned expected=T10_OUTPUT;
        if(n<12)in.endpoint_fault=n+1;
        else if(n==12){in.frame=7;expected=T10_SEQUENCE;}
        else if(n==13){in.height_check_lost=true;in.backup_faults=1;expected=T10_METROLOGY;}
        else if(n==14){in.request.yaw=NAN;expected=T10_INPUT;}
        else if(n==15){in.backup_faults=1;in.corrupt_command_mask=5;expected=T10_QUORUM;}
        else if(n==16){in.position_bias_mask=3;in.backup_faults=2;expected=T10_QUORUM;}
        else {in.request.p[2]=6.;expected=T10_INPUT;}
        reject(&in,expected);
    }
    puts("Latched rejection: 18 scenarios, zero partial plant or endpoint commits.");
}
static void shared_error(void)
{
    start();
    for(unsigned k=0;k<1000;k++){
        T10Input in={.frame=k};
        if(k==100)in.height_check_lost=true;
        if(k>=200){in.height_check_bias=1;in.position_bias_mask=3;}
        advance(&in);
        if(k>=200||k==100)assert(run.last.height_substituted);
    }
    printf("Shared bias with both backup instruments: backup frames %u, final down %.6f m.\n",
           run.backup_ticks,run.plant.body.p[2]);
    assert(run.backup_ticks==800 && fabs(run.plant.body.p[2])<.1);
    start();
    for(unsigned k=0;k<1000;k++){
        T10Input in={.frame=k};
        if(k>=200){in.height_check_bias=1;in.position_bias_mask=3;in.backup_faults=3;}
        advance(&in);
    }
    printf("Known common cause with backups lost: two biased estimates and biased monitor, final down %.6f m.\n",
           run.plant.body.p[2]);
    assert(!run.backup_ticks && run.plant.body.p[2]<-.5);
}
static void loss_cases(void)
{
    for(unsigned j=0;j<6;j++){
        start();
        unsigned isolation=0;
        double peak=0;
        for(unsigned k=0;k<1200;k++){
            T10Input in={.frame=k};
            if(k>=200)in.failed_propulsors=1u<<j;
            advance(&in);
            if(run.last.isolated){
                if(!isolation)isolation=k;
                assert(run.last.isolated==(1u<<j));
                assert(run.last.delivered[j]==0.);
            }
            peak=fmax(peak,run.plant.body.p[2]);
        }
        printf("Station %u loss at 200: isolated %u, peak down %.6f m, unmet %u, backup %u\n",
               j,isolation,peak,run.limited_ticks,run.backup_ticks);
        assert(isolation>200&&isolation<=250);
    }
}
static void annunciation(void)
{
    double load[4];
    const double even[6]={4000,4000,4000,4000,4000,4000};
    const double lt[6]={0,0,4000,0,0,0};
    assert(t10_power(even,load));
    for(unsigned i=0;i<4;i++)assert(load[i]==300.);
    assert(t10_power(lt,load));
    assert(load[0]==100.&&load[1]==0.&&load[2]==0.&&load[3]==100.);
    start();
    for(unsigned k=0;k<140;k++){
        T10Input in={.frame=k,.request_transition=true};
        in.installation.ground_mask=1;in.installation.pilot_idle=true;
        advance(&in);
        A10Panel panel=a10_status(&run.last);
        assert(!run.last.on_ground&&run.last.transition_denied==1u);
        assert(strcmp(panel.action,"HOVER_ONLY")==0 && panel.source[0]=='P');
        assert(run.last.request[0]>20000.);
    }
    T10Record example=run.last;
    example.unmet=5;
    assert(a10_status(&example).constrained_axes==5u);
    T10Input high={.frame=140};
    high.installation.power_kw[1]=1200;
    reject(&high,T10_GUARD);
    assert(run.last.guard_reason==G10_POWER && !strcmp(a10_status(&run.last).action,"STOP_SIM"));
    start();
    T10Input differential={};
    differential.installation.tilt[0]=.1;
    reject(&differential,T10_GUARD);
    assert(!strcmp(a10_status(NULL).source,"NONE"));
    puts("Console: ground input, exit graph, power and tilt guards checked.");
}
int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    printf("State memory %zu bytes\n",sizeof run);
    assert(!t10_init(NULL));
    assert(t10_step(NULL,NULL)==T10_BOOT);
    t10_reset();
    for(unsigned k=0;k<400;k++)assert(t10_tick(k)==0);
    assert(!t10_report());
    reference_and_failure();
#if T10_TRACK_PUBLICATION
    publication();
#endif
    backup_transfer();
    rejection_matrix();
    shared_error();
    loss_cases();
    annunciation();
    puts("Integrated SIL regression complete. No operational authority.");
    return 0;
}
