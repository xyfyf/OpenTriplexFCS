/* Synthetic finite graph only. No transition dynamics or flight authority. */
#include "transition10.h"

typedef struct { uint32_t energy,loss; } Cost;
typedef struct { unsigned count; Cost items[TR10_LABELS]; } Frontier;

static bool fail(Tr10Report *r,Tr10Reason reason,unsigned node,unsigned f,unsigned e)
{
    r->reason=reason;
    r->node=node;
    r->failure=f;
    r->edge=e;
    return false;
}

/* Discard a suffix only when a single alternative dominates it in BOTH
   resources. Combining the two independent minima can invent a false exit. */
static bool insert(Frontier *front,Cost c)
{
    for(unsigned i=0;i<front->count;i++) {
        const Cost old=front->items[i];
        if(old.energy<=c.energy && old.loss<=c.loss) return true;
    }
    unsigned kept=0;
    for(unsigned i=0;i<front->count;i++) {
        const Cost old=front->items[i];
        if(old.energy<c.energy || old.loss<c.loss) front->items[kept++]=old;
    }
    if(kept==TR10_LABELS) return false;
    front->items[kept]=c;
    front->count=kept+1u;
    return true;
}

static bool valid(const Tr10Plan *p,Tr10Report *r)
{
    if(!p || p->nodes<2u || p->nodes>TR10_NODES || p->edges>TR10_EDGES ||
       !p->reserve_kj || !p->reserve_cm)
        return fail(r,TR10_FORMAT,TR10_NONE,TR10_NONE,TR10_NONE);
    unsigned terminal=0;
    for(unsigned i=0;i<p->nodes;i++) {
        const Tr10Node *n=p->node+i;
        if(n->known_mask>TR10_ALL || n->exit_mask>TR10_ALL ||
           (n->terminal!=(n->exit_mask!=0u)))
            return fail(r,TR10_FORMAT,i,TR10_NONE,TR10_NONE);
        if(n->terminal) terminal++;
        for(unsigned f=0;f<TR10_FAILURES;f++)
            if((n->known_mask&(1u<<f))==0u)
                return fail(r,TR10_UNKNOWN,i,f,TR10_NONE);
    }
    if(!terminal || terminal==p->nodes)
        return fail(r,TR10_FORMAT,TR10_NONE,TR10_NONE,TR10_NONE);
    for(unsigned k=0;k<p->edges;k++) {
        const Tr10Edge *e=p->edge+k;
        if(e->from>=p->nodes || e->to>=p->nodes || p->node[e->from].terminal ||
           e->aero_known_mask>TR10_ALL || e->allowed_mask>TR10_ALL)
            return fail(r,TR10_FORMAT,e->from,TR10_NONE,k);
        for(unsigned f=0;f<TR10_FAILURES;f++) {
            unsigned bit=1u<<f;
            if(!(e->aero_known_mask&bit)) return fail(r,TR10_UNKNOWN,e->from,f,k);
            if((e->allowed_mask&bit) && (!e->peak_kw[f] || !e->energy_kj[f]))
                return fail(r,TR10_FORMAT,e->from,f,k);
        }
    }
    return true;
}

/* Reverse topological order, including all permitted edges for this fault.
   Any directed cycle is rejected even if a bypass is present. */
static bool order_for(const Tr10Plan *p,unsigned f,unsigned order[TR10_NODES],
                      Tr10Report *r)
{
    bool done[TR10_NODES]={false};
    unsigned outgoing[TR10_NODES]={0};
    for(unsigned k=0;k<p->edges;k++) {
        const Tr10Edge *e=p->edge+k;
        if(e->allowed_mask&(1u<<f)) outgoing[e->from]++;
    }
    for(unsigned index=0;index<p->nodes;index++) {
        unsigned i=0;
        while(i<p->nodes && (done[i] || outgoing[i])) i++;
        if(i==p->nodes) {
            for(unsigned j=0;j<p->nodes;j++)
                if(!done[j]) return fail(r,TR10_CYCLE,j,f,TR10_NONE);
            return fail(r,TR10_FORMAT,TR10_NONE,f,TR10_NONE);
        }
        order[index]=i;
        done[i]=true;
        for(unsigned k=0;k<p->edges;k++) {
            const Tr10Edge *e=p->edge+k;
            if(e->to==i && (e->allowed_mask&(1u<<f))) outgoing[e->from]--;
        }
    }
    return true;
}

static bool evaluate_fault(const Tr10Plan *p,unsigned f,Tr10Report *r)
{
    Frontier choices[TR10_NODES]={0};
    unsigned order[TR10_NODES];
    if(!order_for(p,f,order,r)) return false;
    for(unsigned index=0;index<p->nodes;index++) {
        const unsigned i=order[index],bit=1u<<f;
        const Tr10Node *n=p->node+i;
        if(n->terminal) {
            /* A terminal is a boundary condition, not another transition. */
            if(n->exit_mask&bit) choices[i].count=1u;
            continue;
        }
        const Tr10Budget b=n->after_loss[f];
        r->evaluated++;
        for(unsigned k=0;k<p->edges;k++) {
            const Tr10Edge *e=p->edge+k;
            if(e->from!=i || !(e->allowed_mask&bit) || e->peak_kw[f]>b.power_kw)
                continue;
            const Frontier *suffix=&choices[e->to];
            for(unsigned j=0;j<suffix->count;j++) {
                const Cost later=suffix->items[j];
                uint64_t energy=(uint64_t)e->energy_kj[f]+later.energy;
                uint64_t loss=(uint64_t)e->loss_cm[f]+later.loss;
                if(energy+p->reserve_kj>b.energy_kj || loss+p->reserve_cm>b.clearance_cm)
                    continue;
                const Cost c={(uint32_t)energy,(uint32_t)loss};
                if(!insert(&choices[i],c)) return fail(r,TR10_FRONTIER_FULL,i,f,k);
            }
        }
        if(!choices[i].count) return fail(r,TR10_NO_EXIT,i,f,TR10_NONE);
    }
    return true;
}
bool tr10_evaluate(const Tr10Plan *plan,Tr10Report *report)
{
    if(!report) return false;
    *report=(Tr10Report){TR10_FORMAT,TR10_NONE,TR10_NONE,TR10_NONE,0};
    if(!valid(plan,report)) return false;
    for(unsigned f=0;f<TR10_FAILURES;f++)
        if(!evaluate_fault(plan,f,report)) return false;
    report->reason=TR10_PASS;
    return true;
}

bool tr10_permit_demo_transition(void)
{
    /* No data-backed aerodynamic envelope exists for this hover-only demo.
       Even a declared candidate exit must fail the completeness check.
       The boundary and reserve placeholders cannot establish capability. */
    const Tr10Plan demo={
        .nodes=2,.edges=1,.reserve_kj=1,.reserve_cm=1,
        .node={{.known_mask=TR10_ALL},
               {.terminal=true,.known_mask=TR10_ALL,.exit_mask=TR10_ALL}},
        .edge={{.from=0,.to=1,.aero_known_mask=0,.allowed_mask=TR10_ALL}}
    };
    Tr10Report r;
    return tr10_evaluate(&demo,&r);
}
