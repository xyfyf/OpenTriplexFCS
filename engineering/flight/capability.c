#include "frame.h"
bool limits8(const State8 *s,const Snapshot8 *i,Bounds8 *b)
{
    for(unsigned j=0;j<6;j++) {
        if(!inside8(s->prior[j],0,12000)||!inside8(i->cap[j],0,12000)) return false;
        if(i->isolated&(1u<<j)){
            b->lo[j]=0;
            b->hi[j]=0;
        }else{
            if(i->cap[j]==0) return false;
            b->lo[j]=clip8(s->prior[j]-1200.,0,12000.);
            b->hi[j]=clip8(s->prior[j]+1200.,0,i->cap[j]);
            if(b->lo[j]>b->hi[j]) return false;
        }
    }
    return true;
}
