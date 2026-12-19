"""Synthetic observations -> C++ ESKF x3 -> C++ triplex -> six-axis plant."""
from bridge import *
from plant import rotate
import math,random
lib=load(sys.argv[1])
lib.nav_start8.restype=None
V16,V13=Dbl*16,Dbl*13
lib.nav_step8.argtypes=[U,U,U,V16,V13]
lib.t6_triplex.argtypes=[ct.POINTER(State),ct.POINTER(Snapshot),ct.POINTER(Report)]
lib.t6_nav_select.argtypes=lib.t6_triplex.argtypes
def run(j,i,fault,seed,method):
    rng=random.Random(seed)
    lib.nav_start8()
    x,y=cg[j]
    p=Plant()
    p.mass=2400.
    p.c['cg_m']=[x,y,0.]
    p.available=[10000]*6
    for st in p.g['stations']:st['max_N']=10000
    a=A0.copy()
    a[1]+=y
    a[2]-=x
    trim=np.linalg.lstsq(a,[p.mass*p.grav,0,0,0],rcond=None)[0]
    s=State(0,0,0,810,x,y,V6(*trim))
    p.x[13:19]=trim.tolist()
    cmd=trim.tolist()+[0.]*10
    p.failed.add(i)
    down=drift=poserr=0.
    used=[0]*3
    stop=-1
    for k in range(1000):
        z=p.x
        f,_=p.wrench(z)
        mag=rotate(z[6:10],[22.,0.,41.],True)
        inputs=(Snapshot*3)()
        replies=(Report*3)()
        mask=int(k%4==0)+2*int(k%5==0)+4*int(k%20==0)
        if fault=='gps_gap' and 50<=k<650: mask&=3
        for lane in range(3):
            v=[v/p.mass+rng.gauss(0,.014) for v in f]+[v+rng.gauss(0,.0003) for v in z[10:13]]
            v+=[v+rng.gauss(0,.06) for v in mag]+[101325*(1+(z[2]+rng.gauss(0,.04))/8434.5)]
            v+=[v+rng.gauss(0,.065) for v in z[:3]]+[v+rng.gauss(0,.014) for v in z[3:6]]
            time=k*5000
            if k==60 and lane<{'clock1':1,'clock2':2}.get(fault,0):time+=25000
            u=V13()
            ok=lib.nav_step8(lane,time,mask,V16(*v),u)
            if not ok:continue
            phi,theta,psi=euler(u[6:10])
            epoch=int(k>=28)
            inputs[lane]=Snapshot(k,k*5000,k*5000,epoch,epoch<<i,1,V3(*u[:3]),V3(*u[3:6]),
                V3(phi,theta,psi),V3(*u[10:13]),math.sin(psi),math.cos(psi),V6(*([10000]*6)))
        old=bytes(s)
        pick=(lib.t6_triplex if method=='out' else lib.t6_nav_select)(s,inputs,replies)
        if pick<0:
            assert bytes(s)==old
            stop=k
            break
        if fault=='clock1' and k>=60:assert pick!=0
        used[pick]+=1
        r=replies[pick]
        assert not r.status and r.seq==k
        poserr=max(poserr,math.dist(inputs[pick].xyz,z[:3]))
        p.step(cmd)
        cmd=list(r.proposal)+[0.]*10
        down=max(down,p.x[2])
        drift=max(drift,math.hypot(*p.x[:2]))
    return [fault,seed,x,y,names[i],s.next,stop,down,drift,poserr,*used,method]
rows=[run(j,i,f,1000+10*j+i,m) for m in ('out','nav') for j in range(9) for i in range(6) for f in ('noise','clock1','clock2','gps_gap')]
save('fusion.csv','fault seed x y lost commits stop_frame peak_down_m drift_m selected_pos_error_m lane0 lane1 lane2 method',rows)
from collections import Counter
print('Fusion commit counts',Counter((r[-1],r[0],r[5]) for r in rows).most_common(12))
assert all(r[5]<=60 for r in rows if r[0]=='clock2')


summary=[]
for method in ('out','nav'):
    for f in ('noise','clock1','clock2','gps_gap'):
        cohort=[r for r in rows if r[0]==f and r[-1]==method]
        done=[r for r in cohort if r[5]==1000]
        assert len(cohort)==54
        if method=='nav':
            expected=60 if f=='clock2' else 1000
            assert all(r[5]==expected for r in cohort)
        summary.append([method,f,len(done),sum(r[5]==0 for r in cohort),min(r[5] for r in cohort),max(r[5] for r in cohort),*[max((r[i] for r in done),default='') for i in (7,8,9)]])
save('fusion_summary.csv','method fault full_5s stop_at_zero min_frames max_frames peak_down_m drift_m max_selected_pos_error_m',summary)
