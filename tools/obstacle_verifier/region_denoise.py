#!/usr/bin/env python3
"""Area-supervised denoising. Ground/traversability is outside this stage.

Clean region labels supervise candidate cells, including ALL points injected inside
an existing obstacle. Model inputs contain noisy evidence only, never clean labels.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
import torch
from torch import nn
from experiment import mesh_points

RES=.1
SAMPLES=48

class RegionDenoiser(nn.Module):
    def __init__(self):
        super().__init__()
        self.points=nn.Sequential(nn.Linear(6,32),nn.ReLU(),nn.Linear(32,48),nn.ReLU())
        self.head=nn.Sequential(nn.Linear(100,48),nn.ReLU(),nn.Linear(48,1))

    def forward(self,points,stats):
        f=self.points(points)
        return self.head(torch.cat((f.max(1).values,f.mean(1),stats),dim=-1)).squeeze(-1)


from region_features import raster, extract


def scene(seed,heldout=False):
    rng=np.random.default_rng(seed);size=40;yy,xx=np.mgrid[:size,:size];clean=np.zeros((size,size),bool)
    for _ in range(2):
        x,y=rng.integers(3,26,2);w,h=rng.integers(5,12,2)
        clean[y:y+h,x:x+w]=True
    # Thin wall plus narrow corridor. Thin real structures remain positive targets.
    y=int(rng.integers(4,33));clean[y:y+1,4:35]=True
    if seed%3==0:
        clean[:,18:21]=False
    radius=rng.uniform(1.5,3.5);cx,cy=rng.uniform(6,33,2);clean|=(xx-cx)**2+(yy-cy)**2<=radius**2
    origins=np.array([-2.,-2.]);coords=np.argwhere(clean)
    mean=rng.uniform(2.,5.) if not heldout else rng.uniform(1.2,4.5)
    repeats=np.maximum(1,rng.poisson(mean,len(coords)))
    cells=np.repeat(coords,repeats,axis=0)
    xy=origins+(cells[:,::-1]+rng.uniform(.05,.95,(len(cells),2)))*RES
    # Includes flat raised platforms, ramps and vertical returns. All are real.
    height=rng.uniform(.15,1.1)
    z=np.full(len(xy),height) if seed%3==0 else rng.uniform(.08,height,len(xy))
    if seed%3==1:z=height+.15*xy[:,0]
    points=np.column_stack((xy,z+rng.normal(0,.002,len(z))))
    noise_count=int(len(points)*rng.uniform(.25,.7))
    noise=np.column_stack((rng.uniform(-2,2,(noise_count,2)),rng.uniform(-.05,1.5,noise_count)))
    return clean,points,np.concatenate((points,noise)),origins


def targets(clean,records):
    # Origin of a point is irrelevant: noise inside true obstacle region is positive.
    return np.array([clean[r['y'],r['x']] for r in records],np.float32)


def dataset(seeds,heldout=False):
    xs=[];ss=[];ys=[]
    rng=np.random.default_rng(741)
    for seed in seeds:
        clean,_,noisy,origin=scene(seed,heldout)
        f,s,records,_=extract(noisy,origin,clean.shape);label=targets(clean,records)
        # Balance candidate types per geometry; no train/test split by adjacent points.
        positive=np.flatnonzero(label);negative=np.flatnonzero(label==0)
        keep=np.concatenate([rng.choice(positive,min(32,len(positive)),replace=False),rng.choice(negative,min(32,len(negative)),replace=False)])
        xs.append(f[keep]);ss.append(s[keep]);ys.append(label[keep])
    return tuple(torch.from_numpy(np.concatenate(a)) for a in [xs,ss,ys])


def predict(model,features,stats):
    with torch.no_grad():return torch.cat([model(x,s).sigmoid() for x,s in zip(torch.from_numpy(features).split(512),torch.from_numpy(stats).split(512))]).numpy()


def map_scores(shape,records,prob):
    scores=np.zeros(shape,np.float32)
    for r,p in zip(records,prob):scores[r['y'],r['x']]=p
    return scores


def reachable(mask):
    free=~mask
    labels,_=ndimage.label(free)
    # Explicit left/right traversing corridor test, without robot footprint inflation.
    left=set(labels[:,0])-{0};right=set(labels[:,-1])-{0}
    return bool(left&right)


def metrics(clean,prediction,noisy):
    true=int(clean.sum());fp=int((prediction&~clean).sum());fn=int((clean&~prediction).sum());initial=int((noisy&~clean).sum())
    observed=clean&noisy
    return {'observed_true_region_retention':float((prediction&observed).sum()/max(1,observed.sum())),'observed_true_cells_removed':int((observed&~prediction).sum()),'false_obstacle_cells':fp,'false_obstacle_area_m2':fp*RES*RES,'missed_obstacle_cells':fn,'true_obstacle_retention':1-fn/max(1,true),'false_area_removed_fraction':1-fp/max(1,initial),'initial_false_cells':initial,'reference_corridor_open':reachable(clean),'result_corridor_open':reachable(prediction)}


def train(output,epochs):
    torch.set_num_threads(2);torch.manual_seed(901)
    start=time.perf_counter();x,s,y=dataset(range(1000,1160));vx,vs,vy=dataset(range(2000,2020),True)
    model=RegionDenoiser();opt=torch.optim.Adam(model.parameters(),lr=.0015)
    # Penalize erosion of real obstacles more strongly than residual false areas.
    criterion=nn.BCEWithLogitsLoss(pos_weight=torch.tensor(3.))
    for epoch in range(epochs):
        order=torch.randperm(len(x));total=0;model.train()
        for idx in order.split(256):
            opt.zero_grad();loss=criterion(model(x[idx],s[idx]),y[idx]);loss.backward();opt.step();total+=float(loss.detach())
        if epoch%5==0 or epoch==epochs-1:print('epoch',epoch+1,'loss',round(total/(len(x)/256),4),flush=True)
    model.eval();prob=predict(model,vx.numpy(),vs.numpy())
    # Threshold selected using validation only. Never tune on the held-out field.
    candidates=[]
    for t in [.2,.3,.4,.5,.6,.7,.8]:
        pred=prob>=t;positive=vy.numpy()>0;fn=(~pred&positive).sum();fp=(pred&~positive).sum();candidates.append((3*fn+fp,t))
    threshold=min(candidates)[1]
    torch.save({'state_dict':model.state_dict(),'threshold':threshold,'task':'candidate-region denoising, keep=1'},output/'region-denoiser.pt')
    reports=[]
    for seed in range(3000,3020):
        clean,_,noisy,origin=scene(seed,True);f,s,records,hit=extract(noisy,origin,clean.shape)
        score=map_scores(clean.shape,records,predict(model,f,s));pred=hit&(score>=threshold)
        reports.append(metrics(clean,pred,hit))
    report={'task':'region-supervised-denoising','parameters':sum(p.numel() for p in model.parameters()),'threshold':threshold,'train_geometries':160,'validation_geometries':20,'heldout_geometries':20,'train_candidates':len(x),'seed':901,'epochs':epochs,'elapsed_seconds':time.perf_counter()-start,'loss':'region BCE, positive(real region) weight 3; origin/noise identity inside region is irrelevant','heldout':reports}
    return model,threshold,report


def field_reference(stl,origin,shape,observed):
    """Known clean geometry supervision, used only for evaluation/export, not inference."""
    import struct
    raw=stl.read_bytes();n=struct.unpack_from('<I',raw,80)[0]
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
    triangles=np.frombuffer(raw,dtype=dtype,offset=84,count=n)['vertices'].astype(float)
    ref=observed.copy()
    # Preserve the existing fixture's upstream height band; not a local fitted floor.
    for tri in triangles:
        if np.min(tri[:,2])<=.05:continue
        a,b,c=(tri[:,:2]-origin)/RES
        low=np.maximum(0,np.floor(np.min([a,b,c],axis=0)).astype(int));high=np.minimum(np.array(shape[::-1])-1,np.ceil(np.max([a,b,c],axis=0)).astype(int))
        denom=(b-a)[0]*(c-a)[1]-(b-a)[1]*(c-a)[0]
        if abs(denom)<1e-9:continue
        xx,yy=np.meshgrid(np.arange(low[0],high[0]+1)+.5,np.arange(low[1],high[1]+1)+.5)
        p=np.column_stack((xx.ravel(),yy.ravel()))-a
        u=(p[:,0]*(c-a)[1]-p[:,1]*(c-a)[0])/denom
        v=((b-a)[0]*p[:,1]-(b-a)[1]*p[:,0])/denom
        inside=(u>=0)&(v>=0)&(u+v<=1)
        ref[(yy.ravel()[inside]-.5).astype(int),(xx.ravel()[inside]-.5).astype(int)]=True
    return ref


def export(model,threshold,report,field,output,public):
    clean_points=mesh_points(field,90000);clean_points=clean_points[(clean_points[:,2]>.05)&(clean_points[:,2]<2.5)]
    origin=np.array([-6.4,-4.4]);shape=(88,128)
    original,_=raster(clean_points,origin,shape)
    reference=field_reference(field,origin,shape,original)
    rng=np.random.default_rng(9811)
    noise=np.column_stack((rng.uniform([-6.3,-4.3],[6.3,4.3],(4200,2)),rng.uniform(.06,1.4,4200)))
    # Noise is injected both inside and outside real regions, without pointwise labels.
    points=np.concatenate((clean_points,noise));f,s,records,hit=extract(points,origin,shape)
    prob=predict(model,f,s);scores=map_scores(shape,records,prob);result=hit&(scores>=threshold)
    field_metrics=metrics(reference,result,hit)
    field_metrics['noisy']=metrics(reference,hit,hit)
    field_metrics['real_region_without_evidence_cells']=int((reference&~hit).sum())
    report['field']=field_metrics
    report['field_source']='complete original mesh, upstream .05..2.5m band; clean reference uses known geometry, not real LiDAR ground truth'
    report['injected_noise_points']=len(noise);report['clean_points']=len(clean_points)
    report['field_source_sha256']=hashlib.sha256(field.read_bytes()).hexdigest()
    report['software']={'torch':torch.__version__,'numpy':np.__version__}
    report['source_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    weight_hash=hashlib.sha256((output/'region-denoiser.pt').read_bytes()).hexdigest()
    public.mkdir(parents=True,exist_ok=True);patches=[];cells=[]
    for r,p in zip(records,prob):
        chosen=r['ids'];offset=len(patches)
        # Binary layout xyz, reference membership (display only), candidate keep score.
        chosen_cells=np.floor((points[chosen,:2]-origin)/RES).astype(int)
        in_bounds=(chosen_cells>=0).all(1)&(chosen_cells<np.array(shape[::-1])).all(1)
        truth=np.zeros(len(chosen));truth[in_bounds]=reference[chosen_cells[in_bounds,1],chosen_cells[in_bounds,0]]
        patches.extend(np.column_stack((points[chosen],truth,np.full(len(chosen),p))).tolist())
        cells.append({k:r[k] for k in ['x','y','evidence_count','central_count']}|{'offset':offset,'count':len(chosen),'plane':None,'keep_score':float(p),'reference_obstacle':bool(reference[r['y'],r['x']])})
    np.asarray(points,dtype='<f4').tofile(public/'cloud.bin');np.asarray(patches,dtype='<f4').tofile(public/'patches.bin')
    meta={'schema_version':2,'task':'region-denoise','source':'原场地加随机噪点 · 区域监督离线实验','width':shape[1],'height':shape[0],'resolution':RES,'origin':origin.tolist(),'point_count':len(points),'hits':(hit*100).ravel().tolist(),'geometry':(reference*100).ravel().tolist(),'model':(result*100).ravel().tolist(),'cells':cells,'threshold':threshold,'weights_sha256':weight_hash,'report':report}
    (public/'view.json').write_text(json.dumps(meta,ensure_ascii=False,separators=(',',':')))
    (output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    np.savez_compressed(output/'field-result.npz',clean_points=clean_points,noise=noise,reference=reference,noisy=hit,result=result,scores=scores,origin=origin)
    print(json.dumps({'parameters':report['parameters'],'threshold':threshold,'field':field_metrics,'weights_sha256':weight_hash},indent=2),flush=True)


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--public',type=Path,required=True);p.add_argument('--field',type=Path,required=True);p.add_argument('--epochs',type=int,default=30);p.add_argument('--reuse',action='store_true');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    if a.reuse:
        torch.set_num_threads(2);saved=torch.load(a.output/'region-denoiser.pt',map_location='cpu',weights_only=True);model=RegionDenoiser().eval();model.load_state_dict(saved['state_dict']);threshold=saved['threshold'];report=json.loads((a.output/'report.json').read_text())
    else:model,threshold,report=train(a.output,a.epochs)
    export(model,threshold,report,a.field,a.output,a.public)
if __name__=='__main__':main()
