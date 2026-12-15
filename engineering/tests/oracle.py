from bridge import *
from scipy.optimize import lsq_linear,linprog
lib=load(sys.argv[1])
rng=np.random.default_rng(807)
diff=[]
for idx in range(2000):
    x,y=cg[idx%9]
    a=A0.copy()
    a[1]+=y
    a[2]-=x
    prior=rng.uniform(0,10000,6)
    lo=np.maximum(prior-1200,0)
    hi=np.minimum(prior+1200,10000)
    if idx%7!=6:lo[idx%7]=hi[idx%7]=0.
    d=rng.uniform([18000,-7000,-7000,-1200],[28000,7000,7000,1200])
    t=V6()
    k=lib.t6_allocate(x,y,V4(*d),V6(*prior),Box(V6(*lo),V6(*hi)),t)
    assert k>0
    live=lo<hi
    scale=np.array([1.,2,2,4])
    h=np.vstack((a[:,live]*scale[:,None],.003*np.eye(sum(live))))
    ref=np.r_[d*scale,.003*prior[live]]
    sol=lsq_linear(h,ref,bounds=(lo[live],hi[live]),method='bvls',tol=1.e-7,max_iter=100)
    assert sol.success
    t=np.array(list(t))
    assert (lo<=t).all() and (t<=hi).all()
    err=max(abs(sol.x-t[live]))
    assert err<.0001,(idx,k,err)
    diff.append([idx,k,err])
save('oracle.csv','sample iterations max_abs_N',diff)
print('worst BVLS difference N',max(r[2] for r in diff))
data=[]
for profile,mass in [(610,2177.243376),(810,2400.)]:
    demands8=D*(mass*9.80665/W)
    for j in range(9):
        for i in range(6):
            ratings=[]
            for d in demands8[j]:
                r=linprog([0.]*6+[1.],A_eq=np.c_[A0,np.zeros(4)],b_eq=d,
                  A_ub=np.c_[np.eye(6),-loss[i]],b_ub=np.zeros(6),bounds=(0,None),method='highs')
                assert r.success
                ratings.append(r.fun)
            data.append([profile,mass,*cg[j],names[i],ratings[0],max(ratings),max(ratings)/.9])
    print(profile, np.array([r[5:] for r in data if r[0]==profile]).max(0))
save('ratings.csv','profile kg x_m y_m lost trim_N box_N box_nominal_90pct_N',data)
# Historical force command vs newly confirmed loss; same previous command,
# not the historical estimator or demand.
log=list(csv.DictReader((root/'config/tail06.csv').open()))
assert log[127]['k']=='127' and log[128]['stop']=='6'
prev=V6(*(float(log[127][n]) for n in names))
rows=[]
for cap in [7000,9000]:
    s=State(128,0,0,610,0,0,prev)
    snap=Snapshot(128,640000,640000,1,4,1,cs=1.,cap=V6(*([cap]*6)))
    r=Report()
    assert lib.t6_frame(s,snap,r)==0 and r.proposal[2]==0 and r.unmet
    assert all(abs(r.proposal[i]-prev[i])<=1200.00001 for i in range(6) if i!=2)
    rows.append([cap,prev[2]-1200,r.proposal[2],r.unmet,*r.residual,*r.proposal])
save('isolation.csv','cap_N previous_low_N new_LT_N unmet dF dL dM dN '+' '.join(names),rows)

