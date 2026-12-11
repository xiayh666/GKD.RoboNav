"""The frozen 6705-parameter RegionDenoiser graph, executed without PyTorch."""
import numpy as np


class RegionModel:
    def __init__(self,arrays):
        self.weights={key:np.ascontiguousarray(arrays[key],dtype=np.float32) for key in [
            'points.0.weight','points.0.bias','points.2.weight','points.2.bias',
            'head.0.weight','head.0.bias','head.2.weight','head.2.bias']}
        expected={'points.0.weight':(32,6),'points.0.bias':(32,),'points.2.weight':(48,32),'points.2.bias':(48,),
                  'head.0.weight':(48,100),'head.0.bias':(48,),'head.2.weight':(1,48),'head.2.bias':(1,)}
        if any(self.weights[key].shape!=shape or not np.isfinite(self.weights[key]).all() for key,shape in expected.items()):
            raise ValueError('invalid frozen model shapes')

    def linear(self,value,name):
        return value@self.weights[name+'.weight'].T+self.weights[name+'.bias']

    def predict(self,features,stats):
        result=[]
        for start in range(0,len(features),256):
            points=features[start:start+256]
            encoded=np.maximum(self.linear(points,'points.0'),0)
            encoded=np.maximum(self.linear(encoded,'points.2'),0)
            combined=np.concatenate((encoded.max(1),encoded.mean(1),stats[start:start+256]),axis=-1)
            hidden=np.maximum(self.linear(combined,'head.0'),0)
            logits=self.linear(hidden,'head.2').reshape(-1)
            result.append(1/(1+np.exp(-np.clip(logits,-80,80))))
        return np.concatenate(result) if result else np.empty(0,dtype=np.float32)
