#!/usr/bin/env python3
"""Reproducible offline experiment. Does not start Arena or command a robot."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import time
import numpy as np
import torch
from torch import nn
from core import Verifier, Frame, draw, features, support_plane, sample_points


def patch(rng, family, heldout=False):
    n = 256
    points = np.column_stack((rng.uniform(-.45,.45,(n,2)),np.zeros(n)))
    slope = rng.uniform(-.28,.28,2) if heldout else rng.uniform(-.16,.16,2)
    ground = points[:,:2] @ slope
    points[:,2] = ground
    truth = np.zeros(n, dtype=np.float32)
    if family in ('wall','post','step'):
        ids = np.arange(100,200)
        height = rng.uniform(.55,.85) if heldout else rng.uniform(.13,.50)
        if family == 'wall':
            points[ids,0] = rng.uniform(-.006,.006,len(ids))
            points[ids,1] = rng.uniform(-.4,.4,len(ids))
            points[ids,2] = points[ids,:2] @ slope + rng.uniform(.0,height,len(ids))
        elif family == 'post':
            radius = rng.uniform(.015,.035) if heldout else rng.uniform(.04,.07)
            angle = rng.uniform(0,2*np.pi,len(ids))
            points[ids,:2] = np.column_stack((radius*np.cos(angle),radius*np.sin(angle)))
            points[ids,2] = points[ids,:2] @ slope + rng.uniform(.0,height,len(ids))
        else:
            points[ids,:2] = rng.uniform([-.15,-.25],[.15,.25],(len(ids),2))
            points[ids,2] = points[ids,:2] @ slope + height
        truth[ids] = ((points[ids,2]-points[ids,:2]@slope) > .08)
    elif family == 'thin':
        inside = np.all(np.abs(points[:,:2]) < .28,axis=1)
        points[inside,2] += rng.uniform(.001,.025)
    elif family == 'ramp':
        # A continuous support plane is not an obstacle merely due to absolute height.
        points[:,2] = points[:,:2] @ slope
    points[:,2] += rng.normal(0,.003,n)
    angle = rng.uniform(-np.pi,np.pi)
    rot = np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
    points[:,:2] = points[:,:2] @ rot
    points += rng.uniform([-3,-3,-.6],[3,3,.8])
    return points,truth


def dataset(seed,count,heldout=False):
    rng=np.random.default_rng(seed)
    xs=[];ys=[];families=[];rejected=0
    for i in range(count):
        family=('flat','thin','ramp','wall','post','step')[i%6]
        p,y=patch(rng,family,heldout)
        plane=support_plane(p)
        if plane is None:
            rejected+=1
            continue
        f=features(p,plane)
        idx=sample_points(f)
        xs.append(f[idx]);ys.append(y[idx]);families.append(family)
    return torch.tensor(np.array(xs)),torch.tensor(np.array(ys)),families,rejected


def metrics(pred,target):
    pred=np.asarray(pred,bool);target=np.asarray(target,bool)
    tp=int((pred&target).sum());fp=int((pred&~target).sum());fn=int((~pred&target).sum());tn=int((~pred&~target).sum())
    return {'tp':tp,'fp':fp,'fn':fn,'tn':tn,'precision':tp/max(1,tp+fp),'recall':tp/max(1,tp+fn),'iou':tp/max(1,tp+fp+fn)}


def mesh_points(path,count=90000):
    data=path.read_bytes();n=struct.unpack_from('<I',data,80)[0]
    if len(data)!=84+n*50:raise ValueError('expected binary STL')
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
    tri=np.frombuffer(data,dtype=dtype,offset=84)['vertices'].astype(float)
    areas=np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)*.5
    rng=np.random.default_rng(1209);ids=rng.choice(n,count,p=areas/areas.sum())
    uv=rng.random((count,2));outside=uv.sum(axis=1)>1;uv[outside]=1-uv[outside]
    t=tri[ids]
    return t[:,0]+uv[:,:1]*(t[:,1]-t[:,0])+uv[:,1:]*(t[:,2]-t[:,0])


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);ap.add_argument('--field',type=Path);ap.add_argument('--epochs',type=int,default=24)
    args=ap.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    torch.set_num_threads(2);torch.manual_seed(410);np.random.seed(410)
    train,y,_,drop=dataset(410,1800)
    test,truth,families,testdrop=dataset(9917,600,True)
    model=Verifier();optimizer=torch.optim.Adam(model.parameters(),lr=.002)
    criterion=nn.BCEWithLogitsLoss(pos_weight=torch.tensor(3.))
    started=time.perf_counter()
    for epoch in range(args.epochs):
        order=torch.randperm(len(train));total=0
        model.train()
        for index in order.split(64):
            optimizer.zero_grad();loss=criterion(model(train[index]),y[index]);loss.backward();optimizer.step();total+=float(loss.detach())
        if epoch%6==0 or epoch==args.epochs-1:print('epoch',epoch+1,'loss',round(total/(len(train)/64),4),flush=True)
    model.eval()
    with torch.no_grad():prob=torch.cat([model(batch).sigmoid() for batch in test.split(64)]).numpy()
    geometry=(test[:,:,2].numpy()>.08)
    prediction=(prob>=.8)&geometry
    report={'experiment':'offline-proposal-verifier-v1','seed':410,'test_seed':9917,'parameters':sum(p.numel() for p in model.parameters()),'epochs':args.epochs,'train_patches':len(train),'heldout_patches':len(test),'rejected_support_train':drop,'rejected_support_test':testdrop,'train_seconds':time.perf_counter()-started,'threshold':.8,'geometric_height_m':.08,'point_geometry':metrics(geometry,truth.numpy()),'point_model':metrics(prediction,truth.numpy()),'per_family':{}}
    # Separate stress test: isolated elevated false returns were absent from training.
    challenge=test.clone();challenge_truth=truth.clone()
    challenge[:,::23,2]=.35;challenge_truth[:,::23]=0
    with torch.no_grad():stress=torch.cat([model(b).sigmoid() for b in challenge.split(64)]).numpy()
    report['unseen_isolated_return_stress']={'geometry':metrics(challenge[:,:,2].numpy()>.08,challenge_truth.numpy()),'model':metrics((stress>=.8)&(challenge[:,:,2].numpy()>.08),challenge_truth.numpy()),'note':'OOD noise challenge, not used to choose checkpoint or threshold'}
    for family in sorted(set(families)):
        idx=np.array(families)==family
        report['per_family'][family]={'geometry':metrics(geometry[idx],truth.numpy()[idx]),'model':metrics(prediction[idx],truth.numpy()[idx])}
    # CPU throughput is a measured batch statistic, not an online worst-case budget.
    with torch.no_grad():
        for _ in range(10):model(test[:32])
        t=time.perf_counter()
        for _ in range(100):model(test[:32])
    report['cpu_batch32_mean_ms']=(time.perf_counter()-t)*10
    torch.save({'state_dict':model.state_dict(),'features':'metric centered xy, local-plane residual z','threshold':.8,'seed':410},args.output/'verifier.pt')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,3,figsize=(13,8),subplot_kw={'projection':'3d'})
    rng=np.random.default_rng(812)
    for ax,family in zip(axes.flat,('flat','thin','ramp','wall','post','step')):
        p,_=patch(rng,family,True);plane=support_plane(p)
        if plane is None:continue
        f=features(p,plane);idx=sample_points(f)
        with torch.no_grad():pr=model(torch.from_numpy(f[idx])[None]).sigmoid()[0].numpy()
        ax.scatter(*f[idx].T,c=pr,vmin=0,vmax=1,cmap='coolwarm',s=8);ax.set_title(family);ax.set_zlim(-.1,.9)
    fig.suptitle('Held-out synthetic patches: model obstacle evidence (blue low / red high)')
    fig.tight_layout();fig.savefig(args.output/'patches.png',dpi=140);plt.close(fig)
    if args.field:
        points=mesh_points(args.field)
        origin=points[:,:2].min(axis=0)-.1;resolution=.1
        shape=np.ceil((points[:,:2].max(axis=0)-origin+.1)/resolution).astype(int)
        hits=np.zeros((shape[1],shape[0]),np.int16)
        # Offline proxy only; does NOT reproduce native density/persistence filtering.
        keep=(points[:,2]>.05)&(points[:,2]<2.5)
        cells=np.floor((points[keep,:2]-origin)/resolution).astype(int)
        hits[cells[:,1],cells[:,0]]=100
        frame=Frame(points,hits,origin,resolution,'mesh-offline','mesh-offline',1,1)
        print('field candidate cells',int((hits==100).sum()),flush=True)
        t=time.perf_counter();baseline=draw(frame);verified=draw(frame,model)
        report['field']={'source_sha256':hashlib.sha256(args.field.read_bytes()).hexdigest(),'evidence':'complete mesh area samples, NOT simulated LiDAR or LIO','candidate_grid':'offline height-selected hit proxy; NOT native observation-filter output','points':len(points),'candidate_cells':int((hits==100).sum()),'candidate_regions':len(verified['candidates']),'geometry_confirmed':baseline['confirmed_cells'],'model_confirmed':verified['confirmed_cells'],'elapsed_seconds':time.perf_counter()-t,'accuracy':'unmeasured: no independently annotated field labels'}
        fig,axes=plt.subplots(1,3,figsize=(15,5))
        extent=[origin[0],origin[0]+shape[0]*resolution,origin[1],origin[1]+shape[1]*resolution]
        for ax,data,title in zip(axes,[hits,baseline['data'],verified['data']],['2D hit proposals (offline proxy)','3D geometry validation','Geometry + small model']):
            if data is hits:rgb=np.where(data[:,:,None]==100,np.array([.15,.15,.15]),np.array([.9,.9,.9]))
            else:
                rgb=np.full((*data.shape,3),.85);rgb[data==0]=[.98,.98,.98];rgb[data==100]=[.35,.18,.65]
            ax.imshow(rgb,origin='lower',extent=extent);ax.set_title(title);ax.set_xlabel('x / m');ax.set_ylabel('y / m')
        fig.suptitle('Existing field mesh offline experiment; gray unconfirmed, purple drawn obstacle')
        fig.tight_layout();fig.savefig(args.output/'field.png',dpi=160);plt.close(fig)
        np.savez_compressed(args.output/'field-result.npz',points=points,hits=hits,origin=origin,resolution=resolution,geometry=baseline['data'],verified=verified['data'])
        (args.output/'field-regions.json').write_text(json.dumps({'candidates':verified['candidates'],'edges_grid_coordinates':verified['edges'],'origin':origin.tolist(),'resolution':resolution},indent=2))
    (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='per_family'},indent=2))

if __name__=='__main__':main()
