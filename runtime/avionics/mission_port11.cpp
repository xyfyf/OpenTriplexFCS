/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "mission_port11.h"
#include <string.h>

const M11Run *p11_live(const P11Mission *state)
{
    return state&&state->initialized&&state->active<2?state->image+state->active:NULL;
}
static void fixture(F11World *w,unsigned profile)
{
    f11_defaults(w);
    if(profile==P11_PROFILE_SUPPLY||profile==P11_PROFILE_SILENT)w->layout=1;
    if(profile==P11_PROFILE_RETAIN)w->mass=2100.;
    if(profile==P11_PROFILE_TURN)w->wind[1]=4.;
}
static bool initialize(void *ctx,unsigned epoch,unsigned profile)
{
    P11Mission *s=static_cast<P11Mission *>(ctx);
    if(!s||!epoch||profile<P11_PROFILE_NOMINAL||profile>P11_PROFILE_NO_EXIT)return false;
    memset(s,0,sizeof *s);
    F11World w;
    fixture(&w,profile);
    if(!m11_init(&s->image[0],&w))return false;
    s->epoch=epoch;
    s->profile=profile;
    s->initialized=true;
    return true;
}
static bool prepare(void *ctx,const L11Sample *sample,int32_t d[4])
{
    P11Mission *s=static_cast<P11Mission *>(ctx);
    const M11Run *live=p11_live(s);
    if(!live||!sample||!d||s->staged||sample->type!=L11_INPUT||
       sample->epoch!=s->epoch||sample->profile!=s->profile||sample->frame!=live->next)return false;
    for(unsigned i=0;i<4;i++)if(sample->field[i]!=0)return false;
    M11Input in={.frame=sample->frame,.substeps=2,.cruise_mps=62.};
    fixture(&in.world,s->profile);
    if(s->profile==P11_PROFILE_TURN)in.turn_rad=-25.*F11_HALF_PI/90.;
    if((s->profile==P11_PROFILE_RETAIN||s->profile==P11_PROFILE_NO_EXIT)&&in.frame>=1000u)
        in.world.failed=1;
    if(in.frame>=7600u){
        switch(s->profile){
        case P11_PROFILE_AIR:
            for(unsigned j=0;j<3;j++)in.pitot_offset[j]=24.;
            break;
        case P11_PROFILE_HEIGHT:
        case P11_PROFILE_HEIGHT_ALL:
            in.height_offset[0]=in.height_offset[1]=1.;
            if(s->profile==P11_PROFILE_HEIGHT_ALL)in.height_offset[2]=1.;
            break;
        case P11_PROFILE_JAM:if(in.frame>=9600u)in.world.jammed=1;break;
        case P11_PROFILE_LOSS:in.world.failed=1;break;
        case P11_PROFILE_PAIR:in.world.supply_fault=3;break;
        case P11_PROFILE_SUPPLY:
        case P11_PROFILE_SILENT:
            in.world.supply_fault=in.voltage_fault=1;
            if(s->profile==P11_PROFILE_SILENT)in.current_fault=1;
            break;
        default:break;
        }
    }
    M11Run *pending=s->image+(1u-s->active);
    if(m11_prepare(live,pending,&in,NULL)!=M11_OK)return false;
    s->staged=true;
    d[0]=(int32_t)pending->last.votes;
    d[1]=(int32_t)pending->last.phase;
    d[2]=(int32_t)pending->last.air_flags;
    d[3]=(int32_t)pending->last.limited;
    return true;
}
static bool commit(void *ctx,unsigned epoch,unsigned frame)
{
    P11Mission *s=static_cast<P11Mission *>(ctx);
    const M11Run *live=p11_live(s);
    if(!live||!s->staged||epoch!=s->epoch||frame!=live->next)return false;
    const M11Run *pending=s->image+(1u-s->active);
    if(pending->next!=frame+1u||pending->terminal||pending->last.frame!=frame)return false;
    s->active=1u-s->active;
    s->staged=false;
    return true;
}
static void discard(void *ctx)
{
    P11Mission *s=static_cast<P11Mission *>(ctx);
    if(s)s->staged=false;
}
P11Application p11_mission(P11Mission *s)
{
    return P11Application{s,initialize,prepare,commit,discard};
}
