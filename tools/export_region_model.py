#!/usr/bin/env python3
"""Export frozen trained tensors for CPU NumPy execution; never trains a model."""
import hashlib
import json
from pathlib import Path
import numpy as np
import torch
root=Path(__file__).resolve().parents[1]
source=root/'models/region-denoiser-v2.pt'
checkpoint=torch.load(source,map_location='cpu',weights_only=True)
arrays={name:tensor.detach().cpu().numpy() for name,tensor in checkpoint['state_dict'].items()}
arrays['source_sha256']=np.array(hashlib.sha256(source.read_bytes()).hexdigest())
arrays['threshold']=np.array(checkpoint['threshold'],dtype=np.float64)
np.savez(root/'models/region-denoiser-v2.npz',**arrays)
print(json.dumps({'source_sha256':str(arrays['source_sha256']),'export_sha256':hashlib.sha256((root/'models/region-denoiser-v2.npz').read_bytes()).hexdigest(),'parameters':sum(value.size for name,value in arrays.items() if name not in ['source_sha256','threshold'])}))
