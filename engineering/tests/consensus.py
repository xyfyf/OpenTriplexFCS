from bridge import *
class Decision(ct.Structure):
    _fields_=fields('status seq valid supporters reference verified matching selected',U)
def prepare(lib):
    for func in [lib.t9_cycle,lib.t9_prepare,lib.t9_finish]:
        func.argtypes=[ct.POINTER(a) for a in (State,Snapshot,Report,Decision)]
    return lib
def sample(n=0):
    js=(Snapshot*3)()
    for j in range(3):
        js[j]=Snapshot(n,n*5000,n*5000,0,0,1,cs=1,cap=V6(*([10000.]*6)))
    return js
def initial():
    return State(0,0,0,810,0,0,V6(*([2400.*9.80665/6.]*6)))
def check():
    lib=prepare(load(sys.argv[1]))
    rows=[]
    def mutation(tag,k,mask,act,expected):
        s=initial()
        orig=bytes(s)
        a=sample()
        d=Decision()
        r=(Report*3)()
        assert lib.t9_prepare(s,a,r,d)==0
        assert orig==bytes(s)
        for j in range(3):
            if mask&(1<<j):act(r[j],k)
        rc=lib.t9_finish(s,a,r,d)
        assert rc==expected and d.status==expected,(tag,mask,k,rc)
        if expected:
            assert bytes(s)==orig and d.selected==3 and d.matching==0
        else:
            assert not (d.matching & mask) and s.next==1
            old=bytes(s)
            assert lib.t9_finish(s,a,r,d)==1 and bytes(s)==old
        rows.append([tag,k,mask,rc])
    setters=[('command',6,lambda r,k:r.proposal.__setitem__(k,r.proposal[k]+1)),
             ('demand',4,lambda r,k:r.demand.__setitem__(k,r.demand[k]+1)),
             ('residual',4,lambda r,k:r.residual.__setitem__(k,float('nan'))),
             ('epoch',1,lambda r,k:setattr(r,'epoch',2)),
             ('mask',1,lambda r,k:setattr(r,'mask',8)),
             ('sequence',1,lambda r,k:setattr(r,'seq',1)),
             ('status',1,lambda r,k:setattr(r,'status',1)),
             ('unmet',1,lambda r,k:setattr(r,'unmet',r.unmet^1))]
    for label,n,act in setters:
        for j in range(n):
            for m in range(1,8):mutation(label,j,m,act,0 if m in (1,2,4) else 2)
    for tag,act in [('invalid',lambda i:setattr(i,'valid',0)),('stale',lambda i:setattr(i,'stamp',1)),
                    ('wrong_epoch',lambda i:setattr(i,'epoch',5)),('bad_cap',lambda i:i.cap.__setitem__(4,0.))]:
        for m in range(1,8):
            s=initial(); a=sample(); orig=bytes(s)
            d=Decision();r=(Report*3)()
            for j in range(3):
                if m&(1<<j):act(a[j])
            rc=lib.t9_cycle(s,a,r,d)
            assert rc==(0 if m in (1,2,4) else 1)
            if rc:assert orig==bytes(s)
            else:assert not (d.matching&m)
            rows.append([tag,0,m,rc])
    save('negative_tests.csv','injection component mask decision',rows)
    # Two agreeing but wrong channels are deliberately retained as counterexamples.
    examples=[]
    for m in [0,1,3,7]:
        s=initial();a=sample();d=Decision();r=(Report*3)()
        for j in range(3):
            if m&(1<<j):a[j].xyz[2]=1.0
        assert lib.t9_cycle(s,a,r,d)==0
        selected=r[d.selected]
        examples.append([m,d.reference,d.matching,selected.demand[0],sum(selected.proposal)])
    assert examples[0][3]==examples[1][3] and examples[2][3]>examples[0][3]
    save('common_error.csv','bias_mask reference approvals requested_N proposed_N',examples)
    print('mutations',len(rows),'common error counterexamples',examples,flush=True)
if __name__=='__main__': check()

