"""Synthetic rigid-body plant. SI, NED inertial frame, FRD body axes.
State [N,E,D, vN,vE,vD, qw,qx,qy,qz, p,q,r, 6 T,6 tilts,4 surfaces].
Quaternion rotates body vectors into NED. No terrain or contact model.
"""
from pathlib import Path
from t6_profile import WEIGHT_KG
import math as m
import json
ROOT=Path(__file__).resolve().parents[1]
DT=.005

def clamp(x,l,h):
    return min(h,max(l,x))

def unit(q):
    n=m.sqrt(sum(t*t for t in q))
    if not m.isfinite(n) or n<1e-12:
        raise ArithmeticError("invalid quaternion")
    return [t/n for t in q]

def from_rpy(a,b,c):
    ca,cb,cc=[m.cos(k/2) for k in (a,b,c)]
    sa,sb,sc=[m.sin(k/2) for k in (a,b,c)]
    return [ca*cb*cc+sa*sb*sc,sa*cb*cc-ca*sb*sc,
            ca*sb*cc+sa*cb*sc,ca*cb*sc-sa*sb*cc]

def euler(q):
    w,x,y,z=unit(q)
    return [m.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
            m.asin(clamp(2*(w*y-x*z),-1,1)),
            m.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]

def rotate(q,v,back=False):
    w,x,y,z=q
    if back:
        w=-w
    a,b,c=v
    i,j,k=2*(y*c-z*b),2*(z*a-x*c),2*(x*b-y*a)
    return [a+w*i+y*k-z*j,b+w*j+z*i-x*k,c+w*k+x*j-y*i]

class Plant:
    def __init__(self):
        load=lambda f:json.loads((ROOT/"config"/f).read_text(encoding="utf8"))
        self.g=load("geometry.json")
        self.c=load("model.json")
        self.mass=WEIGHT_KG
        self.available=[st["max_N"] for st in self.g["stations"]]
        self.grav=self.g["gravity"]
        self.trim=[self.mass*self.grav/6]*6+[0.0]*10
        self.x=[0.0]*6+[1.0,0,0,0]+[0.0]*3+self.trim
        self.dx=0.0
        self.aero_enabled=True
        self.failed=set()
        self.jam=set()
        self.extra=[0.0]*3
        self.wind=list(self.c["wind_ned"])
        if [r["id"] for r in self.g["stations"]]!=["LO","LI","LT","RO","RI","RT"]:
            raise ValueError("station order")
        if self.mass<=0 or min(self.c["inertia_kgm2"])<=0:
            raise ValueError("mass/inertia")

    def wrench(self,s):
        # Actual states, never the requested positions.
        fx=fy=fz=0.0
        L,M,N=self.extra
        a,b,c=self.c["cg_m"]
        for i,st in enumerate(self.g["stations"]):
            t,theta=s[13+i],s[19+i]
            x,y,z=st["x"]-a,st["y"]-b,-c
            X,Z=t*m.sin(theta),-t*m.cos(theta)
            k=st["q_over_t_m"]
            fx+=X
            fz+=Z
            L+=y*Z-k*X
            M+=z*X-x*Z
            N+=-y*X-k*Z
        if self.aero_enabled:
            u,v,w=rotate(unit(s[6:10]),[t-h for t,h in zip(s[3:6],self.wind)],True)
            speed=m.sqrt(u*u+v*v+w*w)
            # Restricted synthetic forward-flow model and separate fuselage drag.
            d=.5*self.c["rho"]*speed
            fx-=d*1.5*u
            fy-=d*3.0*v
            fz-=d*3.5*w
            if u>0:
                al=m.atan2(w,u)
                beta=m.atan2(v,m.hypot(u,w))
                qS=.5*self.c["rho"]*u*u*self.c["area_m2"]
                la,ra,lv,rv=s[25:29]
                cl=clamp(.22+4.0*al,-.9,1.25)
                cd=.04+.07*cl*cl
                fx+=qS*(cl*m.sin(al)-cd*m.cos(al))
                fz-=qS*(cl*m.cos(al)+cd*m.sin(al))
                fy-=qS*.4*beta
                L+=qS*self.c["span_m"]*(.08*(la-ra)-.06*beta)
                M+=qS*self.c["chord_m"]*(-.45*al-.18*(lv+rv))
                N+=qS*self.c["span_m"]*(.12*beta+.05*(lv-rv))
        return [fx,fy,fz],[L,M,N]

    def derivative(self,s,cmd):
        F,(L,M,N)=self.wrench(s)
        acc=[v/self.mass for v in rotate(unit(s[6:10]),F)]
        acc[2]+=self.grav
        w,x,y,z=s[6:10]
        p,q,r=s[10:13]
        a,b,c=self.c["inertia_kgm2"]
        qd=[-.5*(x*p+y*q+z*r),.5*(w*p+y*r-z*q),.5*(w*q+z*p-x*r),.5*(w*r+x*q-y*p)]
        rates=[(L+(b-c)*q*r)/a,(M+(c-a)*r*p)/b,(N+(a-b)*p*q)/c]
        td=[]; ad=[]
        speed=self.c["tilt_rate_rad_s"]
        for i,st in enumerate(self.g["stations"]):
            goal=0.0 if i in self.failed else clamp(cmd[i],0,min(st["max_N"],self.available[i]))
            td.append((goal-s[13+i])/self.c["thrust_tau_s"])
            tilt=clamp(cmd[6+i],0,m.pi/2)
            ad.append(0 if i in self.jam else clamp((tilt-s[19+i])/self.c["tilt_tau_s"],-speed,speed))
        sd=[(clamp(cmd[12+i],-.6,.6)-s[25+i])/self.c["surface_tau_s"] for i in range(4)]
        return s[3:6]+acc+qd+rates+td+ad+sd

    def step(self,cmd):
        if len(cmd)!=16 or not all(map(m.isfinite,cmd)):
            raise ValueError("invalid command")
        n=self.c["substeps"]
        if type(n)!=int or not 1<=n<=32:
            raise ValueError("substeps")
        h=DT/n
        for _ in range(n):
            s=self.x
            def mid(k,t):
                return [i+t*j for i,j in zip(s,k)]
            a=self.derivative(s,cmd)
            b=self.derivative(mid(a,h/2),cmd)
            c=self.derivative(mid(b,h/2),cmd)
            d=self.derivative(mid(c,h),cmd)
            self.x=[i+h*(j+2*k+2*l+o)/6 for i,j,k,l,o in zip(s,a,b,c,d)]
            self.x[6:10]=unit(self.x[6:10])
            if not all(map(m.isfinite,self.x)):
                raise ArithmeticError("non-finite state")
        return self.x
