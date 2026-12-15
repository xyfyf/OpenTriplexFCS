from bridge import *
import struct,math
from cpu import Target
lib=load(sys.argv[1])
targets=[Target(p) for p in sys.argv[2:]]
def pack(obj):
    buf=bytearray()
    for field,t in obj._fields_:
        val=getattr(obj,field)
        if t is U:buf+=struct.pack('>I',val)
        elif t is Dbl:buf+=struct.pack('>d',val)
        else:buf+=struct.pack('>'+str(len(val))+'d',*val)
    assert len(buf)==ct.sizeof(obj)
    return bytes(buf)
def write(m,key,obj):m.u.mem_write(m.addr[key],pack(obj))
def compare(m,key,obj,n):
    a=bytes(m.u.mem_read(m.addr[key],ct.sizeof(obj)))
    b=pack(obj)
    if a[:n]!=b[:n]:raise AssertionError((key,k,a[:n].hex(),b[:n].hex()))
    count=(len(b)-n)//8
    fmt='>'+str(count)+'d'
    v=np.array(struct.unpack(fmt,a[n:]))
    w=np.array(struct.unpack(fmt,b[n:]))
    assert np.max(abs(v-w))<1.e-4,(k,key,v,w)
    return max(abs(v-w))
records=[]
for prof,cap,j,i in [(610,9000,6,0),(810,10000,8,5),(810,9000,8,5)]:
    x,y=cg[j]
    p=Plant()
    if prof==810:p.mass=2400.
    p.c['cg_m']=[x,y,0.]
    p.available=[cap]*6
    for st in p.g['stations']:st['max_N']=cap
    a=A0.copy()
    a[1]+=y
    a[2]-=x
    trim=np.linalg.lstsq(a,[p.mass*p.grav,0,0,0],rcond=None)[0]
    s=State(0,0,0,prof,x,y,V6(*trim))
    p.x[13:19]=trim.tolist()
    pending=trim.tolist()+[0.]*10
    p.failed.add(i)
    differences=[0.]*len(targets)
    for m in targets:write(m,'state8',s)
    for k in range(1000):
        z=p.x
        phi,theta,psi=euler(z[6:10])
        epoch=int(k>=28)
        snap=Snapshot(k,k*5000,k*5000,epoch,epoch<<i,1,V3(*z[:3]),V3(*z[3:6]),
            V3(phi,theta,psi),V3(*z[10:13]),math.sin(psi),math.cos(psi),V6(*([cap]*6)))
        r=Report()
        assert lib.t6_frame(s,snap,r)==0
        for l,m in enumerate(targets):
            write(m,'snapshot8',snap)
            m.invoke('step_model')
            differences[l]=max(differences[l],compare(m,'state8',s,16),compare(m,'report8',r,24))
        p.step(pending)
        pending=list(r.proposal)+[0.]*10
    for path,delta in zip(sys.argv[2:],differences):
        records.append([Path(path).stem,prof,cap,j,names[i],1000,delta])
print('target replay',records)
save('replay.csv','cpu profile cap_N cg_index lost frames max_abs_numeric_delta',records)

