"""Analytical reference trajectory and shadow filter tests, not a flight input."""
from pathlib import Path
import csv,json,struct,sys,subprocess
import numpy as np
from scipy.spatial.transform import Rotation

def require(ok,msg):
    if not ok: raise ValueError(msg)
def synth(name,n):
    dt=.005
    t=np.arange(n)[:,None]*dt
    freq=np.array([.7,1.1,.8])
    scale=np.array([4.,2.,-1.2])
    p=(1-np.cos(t*freq))*scale
    v=scale*freq*np.sin(t*freq)
    a=scale*freq**2*np.cos(t*freq)
    a[:,2]-=9.80665
    r=Rotation.from_euler("xyz",np.sin(t*np.array([1.2,.8,.5]))*np.array([.26,.19,.4]))
    acc=r.inv().apply(a)
    field=r.inv().apply(np.broadcast_to([22.,0.,41.],(n,3)))
    w=np.zeros((n,3))
    w[1:]=(r[:-1].inv()*r[1:]).as_rotvec()/dt
    rng=np.random.default_rng(616)
    acc+=rng.normal(0,.014,(n,3))+[.018,-.013,.024]
    w+=rng.normal(0,.0003,(n,3))+[.0008,-.0004,.001]
    field+=rng.normal(0,.06,(n,3))
    buf=bytearray()
    for k in range(n):
        flags=int(k%4==0)+2*int(k%5==0)+4*int(k%20==0)
        ts=k*5000
        if name=="dropout" and 300<=k<900: flags&=3
        if name=="clock" and k>=120: ts+=25000
        gps=p[k]+rng.normal(0,.065,3)
        speed=v[k]+rng.normal(0,.014,3)
        pressure=101325*(1+(p[k,2]+rng.normal(0,.04))/8434.5)
        tow=(604799000+k*5)%604800000
        age=0
        if name=="bad":
            if k==200: gps[0]+=500
            if k==240: field[k,1]+=100
            if k==280: pressure+=1000
            if k==320: age=5000
            if k==360: tow-=100
        buf+=struct.pack("<20i",ts,flags,*np.rint(acc[k]*1e6).astype(int),
             *np.rint(w[k]*1e6).astype(int),*np.rint(field[k]*1000).astype(int),
             round(pressure*1000),round(300000000+gps[0]/.011131949),
             round(1100000000+gps[1]/(.011131949*.8660254)),round(100000-gps[2]*1000),
             *np.rint(speed*1000).astype(int),tow,age)
    return bytes(buf),p,v,r

def exercise(exe,folder,name,targets):
    n=180 if name=="clock" else 1600
    msg,p,v,r=synth(name,n)
    raw=subprocess.run([exe],input=msg,capture_output=True,check=True).stdout
    require(len(raw)==996*n,"abi")
    log=[]; archive=bytearray(); covs=[]
    for k in range(n):
        record=raw[k*996:(k+1)*996]
        res=struct.unpack("<24i",record[:96])
        require(res[0]==int(name!="clock" or k<120),(name,k,"fault latch"))
        x=np.array(res[2:18])*1e-5
        quat=Rotation.from_quat(x[[7,8,9,6]])
        err=np.degrees((quat.inv()*r[k]).magnitude())
        log.append([k,res[0],res[1],np.linalg.norm(x[:3]-p[k]),np.linalg.norm(x[3:6]-v[k]),
                    err,*res[18:],*x])
        covs.append(np.frombuffer(record,offset=96,dtype="<f4").reshape(15,15))
        archive.extend(msg[80*k:80*k+80]+record[:96])
    (folder/(name+".bin")).write_bytes(archive)
    with (folder/(name+".csv")).open("w",newline="") as f:
        writer=csv.writer(f)
        writer.writerow("k valid flags p_err_m v_err_ms angle_deg bar mag gps rejected_bar rejected_mag rejected_gps N E D vN vE vD qw qx qy qz bax bay baz bgx bgy bgz".split())
        writer.writerows(log)
    P=np.array(covs,dtype=float)
    mineig=float(np.linalg.eigvalsh(P).min())
    require(np.isfinite(P).all() and np.max(abs(P-P.transpose(0,2,1)))<1e-6 and mineig>0,name+" covariance")
    if name=="bad":
        for idx,flag in [(200,4),(240,2),(280,1),(320,1),(360,4)]:
            require(not log[idx][2]&flag,(name,idx))
        require(list(res[21:])==[2,1,2],"unexpected sensor rejects")
    if name=="dropout":
        require(all((row[2]&4)==0 for row in log[300:900]) and log[900][2]&4,name)
    if name=="clock":require(all(row[1]==0 and row[2]==0 for row in log[120:]),name)
    valid=np.array(log)[:,1].astype(bool)
    peaks=np.array(log)[valid,3:6].max(axis=0)
    print(name,"peak errors",peaks,"rejects",res[21:],"min eigenvalue",mineig,flush=True)
    require(all(peaks<np.array([1.0,.45,3.0])),name+" tracking")
    if name!="bad":require(not any(res[21:]),name+" rejection")
    for target in targets:
        target.invoke("nav_reset")
        for k in range(n):
            target.u.mem_write(target.addr["nav_in"],msg[80*k:80*k+80])
            target.invoke("nav_tick")
            y=bytes(target.u.mem_read(target.addr["nav_out"],96))
            require(y==raw[996*k:996*k+96],(name,k,"target deviation"))
    return dict(n=n,valid=int(sum(valid)),peak_error=peaks.tolist(),min_cov_eigenvalue=mineig,
                rejected=res[21:],accepted=res[18:21])

if __name__=="__main__":
    folder=Path(sys.argv[2]);folder.mkdir()
    targets=[]
    if len(sys.argv)>3:
        from cpu import Target
        targets=[Target(f) for f in sys.argv[3:]]
    results={case:exercise(sys.argv[1],folder,case,targets)
             for case in ("nominal","dropout","bad","clock")}
    (folder/"summary.json").write_text(json.dumps(dict(targets=[Path(f).stem for f in sys.argv[3:]],tests=results),indent=2))
