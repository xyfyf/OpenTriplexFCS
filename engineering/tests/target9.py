"""Synthetic ABI replay of state and command agreement, no live bus endpoints."""
from consensus import *
from cpu import Target
import struct
def pack(o):
    b=bytearray()
    for f,t in o._fields_:
        v=getattr(o,f)
        if t in (U,Dbl):b+=struct.pack('>I' if t==U else '>d',v)
        else:b+=struct.pack('>'+str(len(v))+'d',*v)
    assert len(b)==ct.sizeof(o)
    return bytes(b)
def write(m,key,b):
    m.u.mem_write(m.addr[key],b)
def diff(m,key,b):
    x=bytes(m.u.mem_read(m.addr[key],len(b)))
    assert x==b,(k,key)
def height_tests():
    lib.t9_height_gate.argtypes=[ct.POINTER(State),ct.POINTER(Snapshot),U,Dbl]
    lib.t9_pressure_gate.argtypes=[ct.POINTER(State),ct.POINTER(Snapshot),U,V3]
    s=initial()
    s.next=5
    trials=[(5000,0),(4999,7),(25001,7)]
    for t,res in trials:
        a=sample(5)
        assert lib.t9_height_gate(s,a,t,0)==res
    a=sample(5)
    for p in a:
        p.stamp=20000
        p.vel[2]=10.
        p.xyz[2]=-.38
    assert lib.t9_height_gate(s,a,20000,0.)==0
    for vals,mask in [([1,0,0],0),([1,2,3],7),([0,float('nan'),.01],0),([float('nan')]*3,7)]:
        a=sample(5)
        assert lib.t9_pressure_gate(s,a,25000,V3(*vals))==mask
    print('height monitor: 8 boundary vectors OK')
lib=prepare(load(sys.argv[1]))
height_tests()
rows=[]
for path in sys.argv[2:]:
    m=Target(path)
    s=initial()
    write(m,'state8',pack(s))
    count=0
    for k in range(301):
        a=sample(k)
        for j in range(3):
            a[j].xyz[2]=(j-1)*.015
            if k>=64:a[j].epoch=1;a[j].mask=4
        if 100<=k<200:a[1].valid=0
        if 200<=k<250:a[2].xyz[0]=1.
        if k==300:a[0].valid=0;a[1].valid=0
        r=(Report*3)()
        d=Decision()
        rc=lib.t9_cycle(s,a,r,d)
        assert rc==int(k==300)
        write(m,'lanes9',b''.join(pack(x) for x in a))
        m.invoke('step9')
        diff(m,'state8',pack(s))
        diff(m,'decision9',pack(d))
        diff(m,'outputs9',b''.join(pack(x) for x in r))
        count+=1
    rows.append([Path(path).stem,count,s.next,d.status])
print('9 replay',rows)
save('target9.csv','cpu evaluated committed terminal_status',rows)

