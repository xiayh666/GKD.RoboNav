#!/usr/bin/env python3
"""Untuned geometry/pose/latency test suite for a frozen post-training candidate."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from route_sac import Policy
from sac_training.train import evaluate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=12300)
    parser.add_argument('--reference-model', type=Path, help='Compare against an existing deployment instead of upstream')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads(args.model.with_name('manifest.json').read_text())
    radius = manifest['training_robot_radius_m']
    original, candidate = Policy(args.reference_model) if args.reference_model else Policy(), Policy(args.model)
    result = {}
    for name, policy in [('baseline', original), ('candidate', candidate)]:
        report = evaluate(lambda o: policy.predict(o)/[3., 3., 1.5], radius,
                          variants=10, seed_base=args.seed, vary_geometry=True)
        (args.output/(name+'.json')).write_text(json.dumps(report)+'\n')
        result[name] = {k:v for k,v in report.items() if k!='records'}
    result['test_scope'] = '60 cases: six scenario families x ten fresh geometry/yaw/dynamics seeds; not used for training or development feedback'
    result['seed'] = args.seed
    result['model_sha256'] = manifest['actor_sha256']
    result['reference_model_sha256'] = original.sha256
    result['radius_m'] = radius
    (args.output/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
