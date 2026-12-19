/* SPDX-License-Identifier: GPL-3.0-or-later
 * The partition owns a pair of complete SIL images. Only a diagnostic
 * summary traverses the APEX output port. No device control interface. */
#include "app12.h"
#include <string.h>

const B12Run *a12_live(const A12App *a)
{
    return a&&a->initialized&&a->active<2u?a->bank+a->active:NULL;
}

static bool initialize(void *context,unsigned epoch,unsigned profile)
{
    auto *a=static_cast<A12App *>(context);
    if(!a||!epoch||profile<A12_FIRST_PROFILE)return false;
    const char *name=s12_name(profile-A12_FIRST_PROFILE);
    memset(a,0,sizeof *a);
    F11World world;
    f11_defaults(&world);
    if(!s12_lookup(name,&a->scenario)||!b12_init(a->bank,&world,epoch))return false;
    a->profile=profile;
    a->epoch=epoch;
    a->initialized=true;
    return true;
}

static bool prepare(void *context,const L11Sample *sample,int32_t d[4])
{
    auto *a=static_cast<A12App *>(context);
    const B12Run *active=a12_live(a);
    if(!active||!sample||!d||a->pending||a->inhibited||sample->type!=L11_INPUT||
       sample->epoch!=a->epoch||sample->profile!=a->profile||sample->frame!=active->fabric.commits)
        return false;
    /* A partition input only authorizes the next predefined synthetic frame. */
    for(unsigned j=0;j<4;j++)if(sample->field[j])return false;
    M11Input u;
    B12Faults f;
    if(!s12_stimulus(&a->scenario,sample->frame,&u,&f))return false;
    B12Run *next=a->bank+(1u-a->active);
    unsigned status=b12_prepare(active,next,&u,&f);
    a->attempt=next->report;
    if(status!=B12_OK)return false;
    a->pending=true;
    d[0]=(int32_t)next->flight.last.votes;
    d[1]=(int32_t)next->report.destinations;
    d[2]=(int32_t)next->report.stale_grant;
    d[3]=(int32_t)next->report.rejected_mask;
    return true;
}

static bool commit(void *context,unsigned epoch,unsigned frame)
{
    auto *a=static_cast<A12App *>(context);
    const B12Run *live=a12_live(a);
    if(!live||!a->pending||a->inhibited||a->epoch!=epoch||live->fabric.epoch!=epoch||
       live->fabric.commits!=frame||live->flight.next!=frame)return false;
    const B12Run *next=a->bank+(1u-a->active);
    const M11Run *m=&next->flight;
    const B12Report *r=&next->report;
    if(!r->committed||r->cause||r->control||r->frame!=frame||m->last.frame!=frame||
       m->next!=frame+1u||next->fabric.commits!=m->next||next->fabric.epoch!=epoch||
       next->terminal||m->terminal||r->destinations!=1023u||r->no_pair||r->disagreement)return false;
    for(unsigned k=0;k<N12_ENDS;k++){
        const M11Receipt *reply=next->fabric.last+k;
        if(reply->ballot.selected!=m->last.selected||reply->ballot.votes!=m->last.votes||
           reply->ballot.observed!=m->last.primary||reply->ballot.pairs!=next->fabric.last[0].ballot.pairs||
           !m11_commands_equal(&reply->delivered,&m->last_command))return false;
    }
    a->active=1u-a->active;
    a->pending=false;
    return true;
}

static void discard(void *context)
{
    auto *a=static_cast<A12App *>(context);
    if(a){
        a->pending=false;
        a->inhibited=true;
    }
}

P11Application a12_application(A12App *a)
{
    return P11Application{a,initialize,prepare,commit,discard};
}
