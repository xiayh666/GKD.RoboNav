"""Pure NumPy/SciPy features shared by training experiments and live inference."""
import numpy as np
from scipy.spatial import cKDTree
RES=.1
SAMPLES=48

def raster(points,origin,shape):
    cells=np.floor((points[:,:2]-origin)/RES).astype(int)
    valid=(cells>=0).all(1)&(cells<np.array(shape[::-1])).all(1)
    hit=np.zeros(shape,bool);hit[cells[valid,1],cells[valid,0]]=True
    return hit,cells


def extract(points,origin,shape):
    """Query each 2D candidate in same noisy frame. No support plane or height cut."""
    hit,cells=raster(points,origin,shape)
    if not len(points):return np.empty((0,SAMPLES,6),np.float32),np.empty((0,4),np.float32),[],hit
    tree=cKDTree(points)
    distances=tree.query(points,k=min(9,len(points)),workers=2)[0]
    if distances.ndim==1:distances=distances[:,None]
    d3=distances[:,min(3,distances.shape[1]-1)]
    d8=distances[:,-1]
    candidates=np.argwhere(hit);centers=origin+(candidates[:,::-1]+.5)*RES
    # Batch spatial queries preserve the single-query traversal order used in training.
    neighbors=cKDTree(points[:,:2]).query_ball_point(centers,.3,return_sorted=False,workers=2)
    from native_features import pack
    native=pack(points,cells,d3,d8,candidates,centers,neighbors)
    if native is not None:return (*native,hit)
    count=len(candidates);lengths=np.fromiter(map(len,neighbors),int,count=count)
    ids=np.concatenate(neighbors).astype(int);rows=np.repeat(np.arange(count),lengths)
    mask=(cells[ids]==candidates[rows,::-1]).all(1)
    inner=ids[mask];inner_rows=rows[mask];outer=ids[~mask]
    ninner=np.bincount(inner_rows,minlength=count);nouter=lengths-ninner
    start=np.r_[0,np.cumsum(lengths)[:-1]];istart=np.r_[0,np.cumsum(ninner)[:-1]];ostart=np.r_[0,np.cumsum(nouter)[:-1]]
    take=np.minimum(SAMPLES//2,np.maximum(1,ninner));col=np.arange(SAMPLES)[None,:]
    # Exact linspace ranks, including its explicitly assigned final endpoint.
    inner_col=np.where(nouter[:,None]==0,col%take[:,None],col)
    irank=(inner_col*((ninner-1)/np.maximum(1,take-1))[:,None]).astype(int)
    irank=np.where(inner_col==take[:,None]-1,ninner[:,None]-1,irank)
    inner_choice=inner[np.minimum(istart[:,None]+irank,len(inner)-1)]
    outer_col=col-take[:,None];remaining=SAMPLES-take
    orank=(np.maximum(0,outer_col)*((nouter-1)/np.maximum(1,remaining-1))[:,None]).astype(int)
    orank=np.where(outer_col==remaining[:,None]-1,nouter[:,None]-1,orank)
    padded_outer=np.r_[outer,0]
    outer_choice=padded_outer[np.clip(ostart[:,None]+orank,0,len(outer))]
    chosen=np.where((col<take[:,None])|(nouter[:,None]==0),inner_choice,outer_choice)
    # Compute medians by grouped sorts rather than thousands of small Python calls.
    order=np.lexsort((points[ids,2],rows));sorted_z=points[ids[order],2]
    z0=(sorted_z[start+(lengths-1)//2]+sorted_z[start+lengths//2])*.5
    dorder=np.lexsort((d3[inner],inner_rows));sorted_d=d3[inner[dorder]]
    median_d=(sorted_d[istart+(ninner-1)//2]+sorted_d[istart+ninner//2])*.5
    zspan=np.maximum.reduceat(points[inner,2],istart)-np.minimum.reduceat(points[inner,2],istart)
    stats=np.column_stack((np.log1p(ninner),np.log1p(lengths),zspan,median_d)).astype(np.float32)
    records=[{'x':int(x),'y':int(y),'ids':chosen[row],'evidence_count':int(lengths[row]),'central_count':int(ninner[row])} for row,(y,x) in enumerate(candidates)]
    features=np.empty((count,SAMPLES,6),np.float32)
    features[:,:,:2]=points[chosen,:2]-centers[:,None,:]
    features[:,:,2]=points[chosen,2]-z0[:,None]
    features[:,:,3]=np.log1p(d3[chosen]/RES);features[:,:,4]=np.log1p(d8[chosen]/RES)
    features[:,:,5]=(cells[chosen]==candidates[:,None,::-1]).all(2)
    return features,stats,records,hit
