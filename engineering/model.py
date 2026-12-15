import numpy as np, itertools as it
from pathlib import Path
import csv,json
root=Path(__file__).resolve().parent
out=root/'evidence'
out.mkdir(exist_ok=True)
def config(name):
    return json.loads((root/'config'/name).read_text(encoding='utf-8-sig'))
geo=config('geometry.json')
jas=config('jas_reference.json')
names=[i['id'] for i in geo['stations']]
W=jas['reference']['gross_takeoff_lb']*.45359237*geo['gravity']
def save(file,header,rows):
    with (out/file).open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f)
        w.writerow(header.split())
        w.writerows(rows)
cg=[(0.,0.),(.12,0.),(-.12,0.),(0.,.1),(0.,-.1)]+list(it.product([.12,-.12],[.1,-.1]))
corners=np.array(list(it.product([-1,1],repeat=4)))*[.05,.02,.02,.004]
def demands():
    b=np.zeros((9,17,4))
    b[:,1:]=corners
    b[:,:,0]+=1
    for i,(x,y) in enumerate(cg):
        b[i,:,1]-=y*b[i,:,0]
        b[i,:,2]+=x*b[i,:,0]
    return b*W
D=demands()
def matrix(a=.7,b=1.4,c=1.1,s=1,t=-1):
    return np.array([[1.]*6,[4,1.7,c,-4,-1.7,-c],[a,a,-b,a,a,-b],[.08,.08*t,.08*s,-.08,-.08*t,-.08*s]])
triples=list(it.combinations(range(6),3))
def normals(A):
    triples_rows=A.T[triples]
    n=np.column_stack([(-1)**k*np.linalg.det(np.delete(triples_rows,k,axis=2)) for k in range(4)])
    n=n[np.linalg.norm(n,axis=1)>1e-9]
    return np.vstack((n,-n))

A0=matrix()
assert np.allclose(A0.T,[[1,-s['y'],s['x'],s['q_over_t_m']] for s in geo['stations']])
assert names=='LO LI LT RO RI RT'.split() and cg[:5]==list(map(tuple,geo['cg_offsets_m']))
loss=1-np.eye(6)

