#!/usr/bin/env python3
"""Isolate proposal geometry: same rollout model/limits for both proposal families."""
import argparse
import json
from pathlib import Path
import numpy as np
from route_mppi import Planner


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    planner = Planner()
    reference = np.tile([.8, 0.], (planner.config.steps, 1))
    planner.nominal = reference.copy()
    current, _ = planner._sample_noise(reference)
    rng = np.random.default_rng(0)
    previous = rng.normal(0, .6, current.shape)
    for t in range(1, planner.config.steps):
        previous[:, t] = .7*previous[:, t-1]+np.sqrt(1-.7**2)*previous[:, t]
    paths = [planner._rollout(reference[None]+noise, np.zeros(2), np.zeros(2),
                             np.array([-10., -10.]), .1, np.full((200, 200), 10.))[0]
             for noise in [previous, current]]
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharex=True, sharey=True)
    for ax, data, title in zip(axes, paths, ['Previous proposal: short-memory velocity noise',
                                           'Route-frame smooth Gaussian proposal']):
        # Deterministic prefix, never select by cost or appearance.
        for trajectory in data[:128]:
            ax.plot(np.r_[0, trajectory[:, 0]], np.r_[0, trajectory[:, 1]],
                    color='#7256b8', alpha=.13, lw=.8)
        ax.plot([0, 2.24], [0, 0], '--', color='#16836b', lw=1.5)
        ax.scatter([0], [0], c='#222222', s=25)
        ax.set_title(title, fontsize=10)
        ax.set_xlabel('Forward (m)'); ax.set_ylabel('Lateral (m)')
        ax.set_aspect('equal'); ax.grid(alpha=.2)
    fig.suptitle('Same 512-sample batch, dynamics and constraints; first 128 actual rollouts shown', fontsize=11)
    fig.tight_layout(); fig.savefig(args.output, dpi=160)
    metrics = {'scope': 'proposal comparison in empty space; not physical tracking verification',
               'samples': planner.config.samples, 'shown': 128,
               'old_lateral_increment_std': float(np.std(np.diff(previous[:, :, 1], axis=1))),
               'new_lateral_increment_std': float(np.std(np.diff(current[:, :, 1], axis=1))),
               'new_forward_fraction': float(np.mean((reference[None]+current)[:, :, 0] > 0))}
    args.output.with_suffix('.json').write_text(json.dumps(metrics, indent=2)+'\n')
    print(json.dumps(metrics))


if __name__ == '__main__':
    main()
