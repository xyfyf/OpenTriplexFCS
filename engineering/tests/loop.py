from bridge import *
from concurrent.futures import ProcessPoolExecutor
import math
def case(args):
    path,profile,cap,delay,j,i=args
    lib=load(path)
    p=Plant()
    if profile==810:p.mass=2400.
    x,y=cg[j]
    p.c['cg_m']=[x,y,0.]
    p.available=[cap]*6
    for st in p.g['stations']:st['max_N']=cap
    a=A0.copy()
    a[1]+=y
    a[2]-=x
    trim=np.linalg.lstsq(a,[p.mass*p.grav,0,0,0],rcond=None)[0]
    state=State(0,0,0,profile,x,y,V6(*trim))
    p.x[13:19]=trim.tolist()
    pending=trim.tolist()+[0.]*10
    p.failed.add(i)
    stats=[0.]*4
    itmax=0
    count=0
    worst=[0.]*4
    detail=[]
    reason='end'
    sample=(j==8 and i==5 and delay==140)
    for k in range(1001):
        z=p.x
        phi,theta,psi=euler(z[6:10])
        stats=list(map(max,stats,[z[2],math.hypot(*z[:2]),abs(math.degrees(phi)),abs(math.degrees(theta))]))
        if max(abs(phi),abs(theta),abs(psi))>math.pi/6 or abs(z[2])>10:
            reason='out_of_scope'
            break
        if k==1000: break
        changed=int(k*5>=delay)
        snap=Snapshot(k,k*5000,k*5000,changed,changed<<i,1,V3(*z[:3]),V3(*z[3:6]),
                      V3(phi,theta,psi),V3(*z[10:13]),math.sin(psi),math.cos(psi),V6(*([cap]*6)))
        r=Report()
        rc=lib.t6_frame(state,snap,r)
        if rc: raise RuntimeError((args,k,rc))
        assert r.seq==k and r.mask==snap.mask and r.epoch==changed
        if changed: assert r.proposal[i]==0
        assert all(abs(v-pending[l])<=1200.000001 for l,v in enumerate(r.proposal) if not (changed and l==i))
        itmax=max(itmax,r.iterations)
        count+=int(r.unmet!=0)
        worst=list(map(max,worst,map(abs,r.residual)))
        if sample:
            detail.append([k,r.epoch,r.mask,r.unmet,z[2],z[5],*r.residual,*z[13:19],*r.proposal])
        p.step(pending)
        pending=list(r.proposal)+[0.]*10
    if sample:
        save(f'trace_{profile}_{cap}.csv','k epoch mask unmet down_m vdown_mps dF dL dM dN '+' '.join('actual_'+n for n in names)+' '+' '.join('next_'+n for n in names),detail)
    return [profile,cap,delay,x,y,names[i],k,reason,*stats,z[2],z[5],itmax,count,*worst]
if __name__=='__main__':
    groups=[(610,9000,140),(610,8100,140),(810,9000,140),(810,10000,140),
            (810,9900,140),(810,11000,140),(810,10000,50),(810,10000,250)]
    jobs=[(sys.argv[1],*g,j,i) for g in groups for j in range(9) for i in range(6)]
    with ProcessPoolExecutor(7) as pool: rows=list(pool.map(case,jobs,chunksize=3))
    save('closed_loop.csv','profile cap_N delay_ms x y lost frames reason down_peak_m drift_m roll_deg pitch_deg down_end_m vdown_end_mps it_max unmet_frames max_dF_N max_dL_Nm max_dM_Nm max_dN_Nm',rows)
    summary=[]
    for g in groups:
        items=[r for r in rows if tuple(r[:3])==g]
        assert len(items)==54
        n=sum(r[7]=='end' for r in items)
        summary.append([*g,n,54-n,*[max(abs(r[h]) for r in items) for h in range(8,16)],sum(r[15] for r in items)])
    save('summary.csv','profile cap_N delay_ms end_5s truncated peak_down_m drift_m roll_deg pitch_deg end_abs_down_m end_abs_vdown_mps max_iter max_unmet_frames total_unmet_frames',summary)
    ref=list(csv.DictReader((root/'config/transient.csv').open()))
    ref={(float(r['x_m']),float(r['y_m']),r['lost']):r for r in ref if r['controller']=='3' and r['delay_ms']=='140'}
    diff=[]
    for r in rows[:54]:
        b=ref[tuple(r[3:6])]
        diff.append([*r[3:6],*[abs(r[k]-float(b[f])) for k,f in enumerate('peak_down_m drift_max_m roll_abs_deg pitch_abs_deg end_down_m end_vdown_mps'.split(),8)]])
    save('port_diff.csv','x y lost peak_down_m drift_m roll_deg pitch_deg end_down_m end_vdown_mps',diff)
    print('max delta',np.max([r[3:] for r in diff],axis=0))
    assert max(max(r[3:]) for r in diff)<.0001
    print('closed loop',len(rows),sum(r[6] for r in rows))

