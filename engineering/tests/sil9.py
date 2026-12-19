"""Synthetic observations -> C++ ESKF x3 -> C++ triplex -> six-axis plant."""
from consensus import *
from concurrent.futures import ProcessPoolExecutor
from plant import rotate
import math,random
lib=prepare(load(sys.argv[1]))
lib.nav_start8.restype=None
V16,V13=Dbl*16,Dbl*13
lib.nav_step8.argtypes=[U,U,U,V16,V13]
lib.t6_triplex.argtypes=[ct.POINTER(State),ct.POINTER(Snapshot),ct.POINTER(Report)]
lib.t6_nav_select.argtypes=lib.t6_triplex.argtypes
def run(args):
    j,i,fault,seed,warm=args
    baro_rng=random.Random(84000+seed)
    lib.t9_height_gate.argtypes=[ct.POINTER(State),ct.POINTER(Snapshot),U,Dbl]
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

    down=drift=poserr=up=0.
    refs=V3()
    lib.t9_pressure_gate.argtypes=[ct.POINTER(State),ct.POINTER(Snapshot),U,V3]
    used=[0]*3
    stop=-1
    reason=0
    decision=Decision()
    worst=0.
    unmet=0
    trace=[]
    commanded=0
    for k in range(warm+1000):
        rel=k-warm
        if rel==0:p.failed.add(i)
        z=p.x
        f,_=p.wrench(z)
        mag=rotate(z[6:10],[22.,0.,41.],True)
        inputs=(Snapshot*3)()
        replies=(Report*3)()
        mask=int(k%4==0)+2*int(k%5==0)+4*int(k%20==0)
        if fault=='gps_gap' and 50<=rel<650: mask&=3
        for lane in range(3):
            v=[v/p.mass+rng.gauss(0,.014) for v in f]+[v+rng.gauss(0,.0003) for v in z[10:13]]
            v+=[v+rng.gauss(0,.06) for v in mag]+[101325*(1+(z[2]+rng.gauss(0,.04))/8434.5)]
            v+=[v+rng.gauss(0,.065) for v in z[:3]]+[v+rng.gauss(0,.014) for v in z[3:6]]
            if k%4==0:refs[lane]=(v[9]/101325.-1.)*8434.5
            time=k*5000
            if rel==60 and lane<{'clock1':1,'clock2':2}.get(fault,0):time+=25000
            u=V13()
            ok=lib.nav_step8(lane,time,mask,V16(*v),u)
            if not ok:continue
            phi,theta,psi=euler(u[6:10])
            epoch=int(rel>=28)
            if fault in ('common','bias_block','bias_shared','press_common','press_block') and rel>=60 and lane<2:u[2]+=1.
            inputs[lane]=Snapshot(k,k*5000,k*5000,epoch,epoch<<i,1,V3(*u[:3]),V3(*u[3:6]),
                V3(phi,theta,psi),V3(*u[10:13]),math.sin(psi),math.cos(psi),V6(*([10000]*6)))
        old=bytes(s)
        if k%4==0:
            guard_value=z[2]+baro_rng.gauss(0,.04)
            guard_stamp=k*5000
        if fault.startswith('press_'):
            if rel>=60 and k%4==0 and fault in ('press_bad','press_common'):
                refs[0]+=1.
                if fault=='press_common':refs[1]+=1.
            rejected=lib.t9_pressure_gate(s,inputs,guard_stamp,refs)
            if rel==60 and fault=='press_bad':assert rejected==0
            if rel==60 and fault=='press_block':assert rejected==3
        elif fault!='common':
            if fault=='bias_shared' and rel==60:guard_value+=1.
            if fault=='bias_shared' and rel>60 and k%4==0:guard_value+=1.
            if fault=='baro_bad' and rel==60:guard_value+=1.
            rejected=lib.t9_height_gate(s,inputs,guard_stamp,guard_value)
            if fault=='bias_block' and rel==60:assert rejected==3
            if fault=='baro_bad' and rel==60:assert rejected==7

        reason=lib.t9_prepare(s,inputs,replies,decision)
        if reason==0:
            if 60<=rel<110 and fault in ['cmd1','cmd2']:
                for rx in range(1 if fault=='cmd1' else 2):
                    replies[rx].proposal[0]+=400.
            reason=lib.t9_finish(s,inputs,replies,decision)
        assert decision.status==reason
        if reason:
            assert bytes(s)==old and decision.selected==3
            stop=k
            break
        assert decision.matching in (3,5,6,7)
        if fault=='cmd1' and 60<=rel<110:assert not decision.matching&1
        if fault=='clock1' and rel>=60: assert decision.matching==6
        pick=decision.selected
        used[pick]+=1
        r=replies[pick]
        assert not r.status and r.seq==k and s.next==k+1
        assert list(s.prior)==list(r.proposal)
        if rel>=28:assert r.proposal[i]==0.
        if rel>=0:
            commanded+=1
            unmet+=int(bool(r.unmet))
            poserr=max(poserr,math.dist(inputs[decision.reference].xyz,z[:3]))
        p.step(cmd)
        cmd=list(r.proposal)+[0.]*10
        if rel>=0:
            down=max(down,p.x[2])
            up=max(up,-p.x[2])
            drift=max(drift,math.hypot(*p.x[:2]))
            worst=max(worst,abs(p.x[5]))
            if j==8 and i==5 and seed==1085 and warm==0:
                trace.append([rel+1,p.x[2],p.x[5],math.hypot(*p.x[:2]),decision.supporters,decision.matching,r.unmet,r.residual[0]])
    if trace:
        save('demo_'+fault+'.csv','frame down_m vdown_mps drift_m state_mask command_mask unmet force_error_N',trace)
    return [fault,seed,warm,x,y,names[i],commanded,stop,reason,down,drift,poserr,worst,unmet,up,p.x[2],*used]
if __name__=='__main__':
    groups=[(f,0,0) for f in ('noise','clock1','clock2','gps_gap','cmd1','cmd2','common','bias_block','bias_shared','baro_bad','press_bad','press_block','press_common')]
    groups.extend([('noise',200,10000),('noise',200,20000)])
    jobs=[(j,i,f,1000+10*j+i+offset,warm) for f,warm,offset in groups for j in range(9) for i in range(6)]
    with ProcessPoolExecutor(6) as pool:
        rows=list(pool.map(run,jobs,chunksize=5))
    save('decisions.csv','event seed warmup_frames x y lost frames_after_failure stop_absolute decision peak_down_m drift_m max_selected_pos_error_m peak_vspeed_mps unmet_frames peak_up_m end_down_m lane0 lane1 lane2',rows)
    summary=[]
    for k,(event,warm,offset) in enumerate(groups):
        g=rows[k*54:k*54+54]
        assert len(g)==54 and all(r[0]==event for r in g)
        full=[r for r in g if r[6]==1000]
        summary.append([event,warm,offset,len(full),sum(r[8]==1 for r in g),sum(r[8]==2 for r in g),min(r[6] for r in g),max(r[6] for r in g),*[max((r[h] for r in full),default='') for h in range(9,15)],max((abs(r[15]) for r in full),default="")])
    save('decisions_summary.csv','event warmup_frames seed_offset full_5s no_state no_command min_frames max_frames peak_down_m drift_m max_selected_pos_error_m peak_vspeed_mps unmet_frames_max peak_up_m end_abs_down_m',summary)
    print('new SIL groups',summary,flush=True)
    for r in rows:
        if r[0] in ('clock2','cmd2','bias_block','baro_bad','press_block'):
            assert r[6]==60 and r[8]==(2 if r[0]=='cmd2' else 1)
        else:assert r[6]==1000 and r[8]==0,r

