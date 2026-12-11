#!/usr/bin/env python3
"""Frozen region model on same-frame native map evidence. JSONL worker, no controls."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time

MODEL_SHA256 = 'e2eed92b265a75baa76896aedbec0e9567c40c078bcfc06c7b666e0f78838660'
EXPORT_SHA256 = '65ccee151f40cbf3707e12907fd6fa907ac6672bd51b21ebedb21830de5a0afc'
MAX_BYTES = 16 * 1024 * 1024
MAX_POINTS = 120_000


def initialize(weights):
    # Heavy dependencies live exclusively in the persistent inference process.
    sys.path.insert(0, str(Path(__file__).parent / 'obstacle_verifier'))
    import numpy as np
    from region_features import extract, RES
    from region_model import RegionModel
    digest = hashlib.sha256(weights.read_bytes()).hexdigest()
    if digest != MODEL_SHA256:
        raise ValueError('unexpected model weights')
    # The export is numeric tensors only; no pickle or Python objects are loaded.
    export = weights.with_suffix('.npz')
    if hashlib.sha256(export.read_bytes()).hexdigest() != EXPORT_SHA256:
        raise ValueError('unexpected model tensor export')
    with np.load(export, allow_pickle=False) as checkpoint:
        if str(checkpoint['source_sha256']) != digest:
            raise ValueError('wrong model export source')
        model = RegionModel(checkpoint)
        threshold = float(checkpoint['threshold'])
    if not 0 <= threshold <= 1:
        raise ValueError('invalid model threshold')
    return np, model, extract, lambda model, features, stats:model.predict(features,stats), RES, threshold, digest


def infer(context, frame):
    np, model, extract, predict, resolution, threshold, digest = context
    started = time.perf_counter()
    evidence = frame['denoise_evidence']
    if not evidence['complete']:
        raise ValueError('evidence_capacity')
    points = np.asarray(evidence['points'], dtype=np.float64)
    grid = frame['grid']
    if (frame['state'] != 'tracking' or points.ndim != 2 or points.shape[1] != 3
            or not 0 < len(points) <= MAX_POINTS or not np.isfinite(points).all()):
        raise ValueError('invalid_evidence')
    width, height, cell_size = grid['width'], grid['height'], grid['resolution']
    if (not isinstance(width, int) or not isinstance(height, int)
            or not 0 < width * height <= 1_000_000 or min(width, height) <= 0
            or not math.isfinite(cell_size) or not .01 <= cell_size <= 1):
        raise ValueError('invalid_grid')
    raw = np.asarray(grid['data'], dtype=np.int16)
    if raw.shape != (width * height,) or not np.isin(raw, [-1, 0, 100]).all():
        raise ValueError('invalid_grid_data')
    origin = np.asarray(grid['origin'], dtype=float)
    if origin.shape != (2,) or not np.isfinite(origin).all() or (np.abs(origin) > 1e9).any():
        raise ValueError('invalid_origin')
    model_origin = np.floor(origin / resolution) * resolution
    model_shape = tuple(np.ceil((origin + np.array([width, height]) * cell_size - model_origin) / resolution).astype(int)[::-1])
    if np.prod(model_shape) > 1_000_000:
        raise ValueError('model_grid_capacity')
    features, stats, records, _ = extract(points, model_origin, model_shape)
    features_done = time.perf_counter()
    probabilities = predict(model, features, stats) if len(records) else np.empty(0)
    inference_done = time.perf_counter()
    scores = np.full(model_shape, np.nan, dtype=np.float32)
    for record, score in zip(records, probabilities):
        scores[record['y'], record['x']] = score
    indices = np.flatnonzero(raw == 100)
    centers = origin + np.column_stack((indices % width + .5, indices // width + .5)) * cell_size
    xy = np.floor((centers - model_origin) / resolution).astype(int)
    values = scores[xy[:, 1], xy[:, 0]]
    # Lack of evidence never becomes a free-space conclusion or an automatic deletion.
    removed = indices[np.isfinite(values) & (values < threshold)]
    cleaned = raw.copy()
    cleaned[removed] = -1
    return {
        'generation': frame['generation'], 'resets': frame['resets'], 'source_epoch': frame.get('source_epoch', 0),
        'sequence': frame['sequence'], 'time_ns': frame['time_ns'],
        'map_revision': evidence['map_revision'],
        'position_m': frame.get('position_m'), 'orientation_xyzw': frame.get('orientation_xyzw'),
        'trajectory': frame.get('trajectory', []),
        'raw_grid': grid, 'grid': {**grid, 'data': cleaned.tolist()},
        'raw_hit_cells': int(len(indices)), 'removed_cells': int(len(removed)),
        'kept_hit_cells': int(len(indices) - len(removed)),
        'unconfirmed_cells': int(np.isnan(values).sum()),
        'evidence_points': len(points), 'model_candidates': len(records),
        'model_sha256': digest, 'threshold': threshold,
        'model_resolution': resolution,
        'timings_ms': {'features': round((features_done-started)*1000, 3),
                       'network': round((inference_done-features_done)*1000, 3),
                       'total': round((time.perf_counter()-started)*1000, 3)},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, required=True)
    args = parser.parse_args()
    context = initialize(args.weights)
    while True:
        line = sys.stdin.buffer.readline(MAX_BYTES + 1)
        if not line:
            return
        if len(line) > MAX_BYTES or not line.endswith(b'\n'):
            raise ValueError('input_capacity')
        try:
            frame = json.loads(line)
            result = {'state': 'ready', 'result': infer(context, frame)}
            if '_postfilter' in frame:
                from pointcloud_mask import postprocess_neural
                config = frame['_postfilter']
                result = postprocess_neural({**result, '_input_frame': frame}, **config)
                result['_postfilter'] = config
        except (ValueError, KeyError, TypeError, IndexError):
            result = {'state': 'unavailable', 'reason': 'invalid_or_incomplete_evidence', 'result': None}
        sys.stdout.write(json.dumps(result, separators=(',', ':'), allow_nan=False) + '\n')
        sys.stdout.flush()


if __name__ == '__main__':
    main()
