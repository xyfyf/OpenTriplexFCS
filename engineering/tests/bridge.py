from pathlib import Path
import ctypes as ct,sys,os
os.environ['T6_PROFILE']='J24'
os.environ['OPENBLAS_NUM_THREADS']='1'
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root),str(root/'sim')]
from model import *
from plant import Plant,euler
U=ct.c_uint32
Dbl=ct.c_double
V3,V4,V6=Dbl*3,Dbl*4,Dbl*6
def fields(names,t):
    return [(n,t) for n in names.split()]
class Snapshot(ct.Structure):
    _fields_=fields('seq stamp now epoch mask valid',U)+fields('xyz vel rpy rates',V3)+fields('sn cs',Dbl)+[('cap',V6)]
class State(ct.Structure):
    _fields_=fields('next epoch mask profile',U)+fields('x y',Dbl)+[('prior',V6)]
class Report(ct.Structure):
    _fields_=fields('seq epoch mask iterations unmet status',U)+[('demand',V4),('proposal',V6),('residual',V4)]
class Box(ct.Structure):
    _fields_=fields('lo hi',V6)
def load(path):
    lib=ct.CDLL(str(Path(path).resolve()))
    lib.t6_frame.argtypes=[ct.POINTER(c) for c in (State,Snapshot,Report)]
    lib.t6_allocate.argtypes=[Dbl,Dbl,V4,V6,ct.POINTER(Box),V6]
    return lib

