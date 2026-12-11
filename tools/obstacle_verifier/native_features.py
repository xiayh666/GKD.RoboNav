"""Optional native packing, with the NumPy implementation retained as fallback."""
import ctypes
from functools import lru_cache
from pathlib import Path
import numpy as np

@lru_cache(maxsize=1)
def kernel():
    path=Path(__file__).resolve().parents[2]/'target/obstacle-verifier/features.so'
    if not path.is_file():return None
    library=ctypes.CDLL(str(path));function=library.region_features
    double=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS');integer=np.ctypeslib.ndpointer(dtype=np.int64,flags='C_CONTIGUOUS');single=np.ctypeslib.ndpointer(dtype=np.float32,flags='C_CONTIGUOUS')
    function.argtypes=[ctypes.c_int64]*3+[double,integer,double,double,integer,double,integer,integer,single,single,integer];function.restype=ctypes.c_int
    return function

def pack(points,cells,d3,d8,candidates,centers,neighbors):
    function=kernel()
    if function is None:return None
    lengths=np.fromiter(map(len,neighbors),np.int64,count=len(candidates));offsets=np.r_[0,np.cumsum(lengths)].astype(np.int64)
    indices=np.concatenate(neighbors).astype(np.int64);n=len(candidates)
    features=np.empty((n,48,6),np.float32);stats=np.empty((n,4),np.float32);chosen=np.empty((n,48),np.int64)
    code=function(len(points),n,len(indices),np.ascontiguousarray(points,dtype=np.float64),np.ascontiguousarray(cells,dtype=np.int64),np.ascontiguousarray(d3),np.ascontiguousarray(d8),np.ascontiguousarray(candidates,dtype=np.int64),np.ascontiguousarray(centers),offsets,indices,features,stats,chosen)
    if code:raise ValueError('invalid native feature inputs: '+str(code))
    records=[{'x':int(x),'y':int(y),'ids':chosen[row],'evidence_count':int(lengths[row]),'central_count':int(round(np.expm1(stats[row,0])))} for row,(y,x) in enumerate(candidates)]
    return features,stats,records
