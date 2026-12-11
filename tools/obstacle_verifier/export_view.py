#!/usr/bin/env python3
"""Export original experiment evidence and frozen model predictions for inspection."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
import torch
from scipy.spatial import cKDTree
from core import Verifier,support_plane,features,sample_points

def main():
 p=argparse.ArgumentParser();p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 torch.set_num_threads(2);a.output.mkdir(parents=True,exist_ok=True)
 data=np.load(a.experiment/'field-result.npz',allow_pickle=False)
 points=data['points'];hits=data['hits'];origin=data['origin'];resolution=float(data['resolution'])
 checkpoint=torch.load(a.experiment/'verifier.pt',map_location='cpu',weights_only=True)
 model=Verifier().eval();model.load_state_dict(checkpoint['state_dict'])
 tree=cKDTree(points[:,:2]);patches=[];cells=[]
 for y,x in np.argwhere(hits==100):
  center=origin+(np.array([x,y])+.5)*resolution
  local=points[tree.query_ball_point(center,.45)];plane=support_plane(local)
  offset=len(patches)
  if len(local):
   index=sample_points(local if plane is None else features(local,plane));sample=local[index]
   if plane is not None:
    f=features(local,plane)[index]
    with torch.no_grad():prob=model(torch.from_numpy(f)[None]).sigmoid()[0].numpy()
    residual=f[:,2]
   else:prob=np.full(len(index),-1);residual=np.full(len(index),np.nan)
   # xyz(world), height above fitted support, model score. NaN residual only in binary.
   patches.extend(np.column_stack((sample,residual,prob)).tolist())
  cells.append({'x':int(x),'y':int(y),'offset':offset,'count':len(patches)-offset,'evidence_count':len(local),'plane':None if plane is None else plane.tolist()})
 np.asarray(points,dtype='<f4').tofile(a.output/'cloud.bin')
 np.asarray(patches,dtype='<f4').tofile(a.output/'patches.bin')
 meta={'schema_version':1,'source':'既有场地网格离线采样','width':int(hits.shape[1]),'height':int(hits.shape[0]),'origin':origin.tolist(),'resolution':resolution,'point_count':len(points),'hits':hits.ravel().tolist(),'geometry':data['geometry'].ravel().tolist(),'model':data['verified'].ravel().tolist(),'cells':cells,'weights_sha256':hashlib.sha256((a.experiment/'verifier.pt').read_bytes()).hexdigest(),'report':json.loads((a.experiment/'report.json').read_text())}
 (a.output/'view.json').write_text(json.dumps(meta,ensure_ascii=False,separators=(',',':')))
 print(json.dumps({'cells':len(cells),'points':len(points),'patch_samples':len(patches),'weights_sha256':meta['weights_sha256']}))
if __name__=='__main__':main()
