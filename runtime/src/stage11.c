/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "stage11.h"
#include <string.h>

bool s11_start(S11Trial *s,unsigned epoch,unsigned profile)
{
    if(!s||!epoch||!profile)return false;
    memset(s,0,sizeof *s);
    if(!t10_init(&s->image[0]))return false;
    s->epoch=epoch;
    s->profile=profile;
    s->initialized=true;
    return true;
}
const T10Run *s11_current(const S11Trial *s)
{
    return s&&s->initialized&&s->active<2?&s->image[s->active]:NULL;
}
const T10Run *s11_pending(const S11Trial *s)
{
    return s11_current(s)&&s->open?&s->image[1u-s->active]:NULL;
}
void s11_abort(S11Trial *s)
{
    if(s)s->open=false;
}
bool s11_prepare(S11Trial *s,const T10Input *input,const V11Pair *sensors)
{
    const T10Run *live=s11_current(s);
    if(!live||!input||!sensors||s->open||input->frame!=live->sink.committed)
        return false;
    T10Run *next=&s->image[1u-s->active];
    *next=*live;
    s->failure=t11_step(next,input,sensors);
    if(s->failure||next->sink.committed!=input->frame+1u||
       next->allocator.next!=next->sink.committed||next->last.endpoint_mask!=63u)
        return false;
    s->open=true;
    return true;
}
bool s11_sample(S11Trial *s,const L11Sample *sample,int32_t diagnostic[4])
{
    const T10Run *live=s11_current(s);
    if(!live||!sample||!diagnostic||sample->epoch!=s->epoch||
       sample->profile!=s->profile||sample->type!=L11_INPUT)return false;
    T10Input input={.frame=sample->frame};
    for(unsigned j=0;j<3;j++)input.request.p[j]=.001*(double)sample->field[j];
    input.request.yaw=.001*(double)sample->field[3];
    V11Pair w=v11_instruments(sample->frame,live->plant.body.p[2],live->plant.body.v[2]);
    if(!s11_prepare(s,&input,&w))return false;
    const T10Record *r=&s11_pending(s)->last;
    diagnostic[0]=(int32_t)r->authority;
    diagnostic[1]=(int32_t)r->isolated;
    diagnostic[2]=(int32_t)r->suspect_down;
    diagnostic[3]=(int32_t)r->conditioned_down;
    return true;
}
bool s11_commit(S11Trial *s,unsigned epoch,unsigned frame)
{
    const T10Run *next=s11_pending(s);
    if(!next||s->epoch!=epoch||next->last.frame!=frame||next->terminal||
       next->sink.committed!=frame+1u||s11_current(s)->sink.committed!=frame)return false;
    s->active=1u-s->active;
    s->open=false;
    return true;
}
