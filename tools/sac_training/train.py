#!/usr/bin/env python3
"""Fine-tune pinned SAC weights, report fixed-suite results, export a separate actor."""
import argparse
import copy
import hashlib
import io
import json
import math
from pathlib import Path
import sys
import time
import urllib.request
import zipfile

import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import DummyVecEnv

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from route_sac import Policy
from sac_training.environment import ArenaEnv, evaluation_cases

CHECKPOINT_SHA256 = '418c2878efb76be1a1c222fef310c210fb52f1e5a5f16b3a30620d0f371db37f'
UPSTREAM = 'https://raw.githubusercontent.com/Rishikesh0523/DRL_Robotics_SAC_PPO/2aa8772cf03655660391f303cf17ddf480f1d861/models/sac_best.zip'


def evaluate(predict, radius, variants=3, seed_base=9000, vary_geometry=False):
    records = []
    for case in evaluation_cases():
        for variant in range(variants):
            task = copy.deepcopy(case)
            rng = np.random.default_rng(seed_base+variant)
            yaw = float(rng.uniform(-math.pi, math.pi)) if vary_geometry else [0., .7, -1.2][variant]
            if vary_geometry:
                scale = float(rng.uniform(.85, 1.1))
                task['start'] = (np.asarray(task['start'])*scale).tolist()
                task['route'] = (np.asarray(task['route'])*scale).tolist()
                for key in ('boxes', 'circles'):
                    if key in task.get('world', {}):
                        task['world'][key] = (np.asarray(task['world'][key])*scale).tolist()
            env = ArenaEnv(radius=radius, case={**task, 'yaw': yaw}, randomize=variant>0)
            observation, _ = env.reset(seed=seed_base+variant)
            for _ in range(800):
                observation, _, terminated, truncated, info = env.step(predict(observation))
                if terminated or truncated:
                    break
            records.append({'case': case['name'], 'variant': variant, **info,
                            'trajectory': env.trajectory, 'world': task.get('world', {}),
                            'route': task['route'], 'start': task['start']})
    successful = [r for r in records if r['is_success']]
    return {'episodes': len(records), 'success_rate': sum(r['is_success'] for r in records)/len(records),
            'collision_rate': sum(r['collision'] for r in records)/len(records),
            'successful_mean_time_s': float(np.mean([r['time_s'] for r in successful])) if successful else None,
            'peak_speed_mps': max(r['max_speed_mps'] for r in records), 'records': records}


def export(model, output, footprint, provenance):
    output.mkdir(parents=True, exist_ok=True)
    state = model.policy.state_dict()
    keys = [f'actor.{layer}.{suffix}' for layer in ['latent_pi.0', 'latent_pi.2', 'mu'] for suffix in ['weight', 'bias']]
    tensors = {k: state[k].detach().cpu().numpy() for k in keys}
    np.savez(output/'actor.npz', **tensors)
    manifest = {'algorithm': 'SAC', 'actor_sha256': hashlib.sha256((output/'actor.npz').read_bytes()).hexdigest(),
                'action_scale': [3., 3., 1.5], 'training_robot_radius_m': footprint['radius_m'],
                'footprint': footprint, 'training_max_speed_mps': 3., 'training_acceleration_mps2': 2.,
                'observation': '16D upstream layout; last publication-frame command; virtual yaw; fixed sequential waypoints',
                'deployment_status': 'offline_candidate_not_deployed', **provenance}
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    observations = np.random.default_rng(83).uniform(-1., 8., (512, 16)).astype(np.float32)
    with torch.no_grad():
        reference = model.policy.actor(torch.as_tensor(observations, device=model.device), deterministic=True).cpu().numpy()*[3., 3., 1.5]
    policy = Policy(output/'actor.npz')
    error = float(np.max(np.abs(np.stack([policy.predict(o) for o in observations])-reference)))
    if error>2e-5:
        raise ValueError(f'Export numerical mismatch {error}')
    manifest.update(export_max_abs_error=error, export_test_observations=512)
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return manifest


def initialize(model, checkpoint):
    # Read only tensors from the pinned artifact, never its cloudpickle metadata.
    data = checkpoint.read_bytes()
    if hashlib.sha256(data).hexdigest()!=CHECKPOINT_SHA256:
        raise ValueError('Upstream checkpoint checksum mismatch')
    archive = zipfile.ZipFile(io.BytesIO(data))
    state = torch.load(io.BytesIO(archive.read('policy.pth')), map_location='cpu', weights_only=True)
    model.policy.load_state_dict(state, strict=True)
    # Same physical action now occupies 1/4 of the normalized planar action range.
    # Transform both critics' first action columns to preserve that Q interpretation.
    with torch.no_grad():
        for critics in [model.policy.critic, model.policy.critic_target]:
            for network in critics.q_networks:
                network[0].weight[:, -3:] *= torch.tensor([4., 4., 1.], device=model.device)
        model.policy.actor.log_std.bias[:2] -= math.log(4.)
        model.policy.actor.mu.weight[:2] /= 4.
        model.policy.actor.mu.bias[:2] /= 4.
    original = Policy()
    # Preserve original mean physical actions while changing tanh output scale.
    rng = np.random.default_rng(73)
    obs = np.zeros((4096, 16), np.float32)
    obs[:, :10] = rng.uniform(.2, 10., (len(obs), 10))
    obs[:, 10] = rng.uniform(.1, 10., len(obs))
    obs[:, 11] = rng.uniform(-math.pi, math.pi, len(obs))
    obs[:, 12:15] = rng.uniform([-.75, -.75, -1.5], [.75, .75, 1.5], (len(obs), 3))
    obs[:, 15] = np.linalg.norm(obs[:, 12:14], axis=1)
    expected = np.stack([original.predict(o) for o in obs])/[3., 3., 1.5]
    x = torch.as_tensor(obs, device=model.device)
    y = torch.as_tensor(expected, device=model.device, dtype=torch.float32)
    optimizer = torch.optim.Adam(model.policy.actor.parameters(), lr=1e-4)
    for _ in range(400):
        indices = torch.randint(len(x), (256,), device=model.device)
        loss = torch.nn.functional.mse_loss(model.policy.actor(x[indices], deterministic=True), y[indices])
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
    with torch.no_grad():
        mse = float(torch.mean((model.policy.actor(x, deterministic=True)-y)**2))
    if mse>.025:
        raise ValueError(f'Warmstart changes mean actions excessively: MSE={mse}')
    return {'warmstart_normalized_action_mse': mse, 'source': UPSTREAM,
            'checkpoint_sha256': CHECKPOINT_SHA256,
            'initialization': 'pretrained full policy tensors; critic action columns rescaled; actor mean distilled to preserve physical commands; fresh optimizers/replay'}


class Progress(BaseCallback):
    def __init__(self, root, started):
        super().__init__()
        self.root, self.started, self.last = root, started, 0
        self.episodes = []

    def _on_step(self):
        for done, info in zip(self.locals.get('dones', []), self.locals.get('infos', [])):
            if done:
                self.episodes.append({k: info.get(k) for k in ['is_success', 'collision', 'time_s', 'max_speed_mps']})
        self.episodes = self.episodes[-100:]
        if self.num_timesteps-self.last>=5000:
            self.last = self.num_timesteps
            record = {'steps': self.num_timesteps, 'wall_s': time.monotonic()-self.started,
                      'recent_episodes': len(self.episodes),
                      'recent_success': np.mean([e['is_success'] for e in self.episodes]).item() if self.episodes else None,
                      'recent_collision': np.mean([e['collision'] for e in self.episodes]).item() if self.episodes else None}
            (self.root/'progress.json').write_text(json.dumps(record, indent=2)+'\n')
            print(json.dumps(record), flush=True)
        return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--footprint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=160000)
    parser.add_argument('--envs', type=int, default=8)
    parser.add_argument('--device', default='cuda')
    parser.add_argument('--seed', type=int, default=17)
    parser.add_argument('--resume-policy', type=Path, help='Our own previous checkpoint tensors, not external metadata')
    args = parser.parse_args()
    if args.output.exists():
        raise ValueError('Use a new output directory; previous results are preserved')
    args.output.mkdir(parents=True)
    torch.set_num_threads(2)
    footprint = json.loads(args.footprint.read_text())
    if not .05<footprint['radius_m']<1.:
        raise ValueError('Invalid measured footprint')
    checkpoint = args.output/'upstream.zip'
    if not args.resume_policy:
        checkpoint.write_bytes(urllib.request.urlopen(UPSTREAM, timeout=30).read(8*1024*1024))
    env = DummyVecEnv([lambda: ArenaEnv(radius=footprint['radius_m'], speed=1.) for _ in range(args.envs)])
    model = SAC('MlpPolicy', env, policy_kwargs={'net_arch': [256, 256]}, device=args.device, seed=args.seed,
                learning_rate=1e-4, buffer_size=200000, learning_starts=5000,
                batch_size=256, train_freq=1, gradient_steps=1, ent_coef='auto_0.02', verbose=0)
    if args.resume_policy:
        previous_manifest = json.loads((args.resume_policy.parent/'candidate/manifest.json').read_text())
        if previous_manifest.get('action_scale') != [3., 3., 1.5]:
            raise ValueError('Resume requires a previous candidate with the same physical action units')
        archive = zipfile.ZipFile(args.resume_policy)
        state = torch.load(io.BytesIO(archive.read('policy.pth')), map_location='cpu', weights_only=True)
        model.policy.load_state_dict(state, strict=True)
        provenance = {'source': str(args.resume_policy.resolve()),
                      'checkpoint_sha256': hashlib.sha256(args.resume_policy.read_bytes()).hexdigest(),
                      'initialization': 'previous 3m/s candidate full policy tensors; unchanged action units; fresh optimizer/replay'}
    else:
        provenance = initialize(model, checkpoint)
    (args.output/'initialization.json').write_text(json.dumps(provenance, indent=2)+'\n')
    print(json.dumps(provenance), flush=True)
    baseline = Policy()
    initial = evaluate(lambda o: baseline.predict(o)/[3., 3., 1.5], footprint['radius_m'])
    (args.output/'baseline.json').write_text(json.dumps(initial)+'\n')
    print(json.dumps({'baseline': {k:v for k,v in initial.items() if k!='records'}}), flush=True)
    started = time.monotonic()
    callback = Progress(args.output, started)
    stages = [(3., 1.)] if args.resume_policy else [(1., .2), (2., .3), (3., .5)]
    for speed, fraction in stages:
        env.set_attr('speed', speed)
        model.learn(total_timesteps=max(args.envs, int(args.steps*fraction)), callback=callback, reset_num_timesteps=False)
        model.save(args.output/f'stage-{speed:g}mps')
        print(json.dumps({'stage_complete_mps': speed, 'steps': model.num_timesteps}), flush=True)
    model.save_replay_buffer(args.output/'replay-buffer.pkl')
    manifest = export(model, args.output/'candidate', footprint, {**provenance, 'training_steps': model.num_timesteps, 'seed': args.seed})
    candidate = Policy(args.output/'candidate/actor.npz')
    result = evaluate(lambda o: candidate.predict(o)/[3., 3., 1.5], footprint['radius_m'])
    (args.output/'candidate-evaluation.json').write_text(json.dumps(result)+'\n')
    pairs = [{'case': a['case'], 'variant': a['variant'], 'both_succeeded': a['is_success'] and b['is_success'],
              'baseline_s': a['time_s'], 'candidate_s': b['time_s']} for a,b in zip(initial['records'], result['records'])]
    common = [p for p in pairs if p['both_succeeded']]
    comparison = {'baseline': {k:v for k,v in initial.items() if k!='records'},
                  'candidate': {k:v for k,v in result.items() if k!='records'}, 'pairs': pairs,
                  'common_success_time_ratio': sum(p['candidate_s'] for p in common)/sum(p['baseline_s'] for p in common) if common else None,
                  'training_wall_s': time.monotonic()-started, 'model': manifest,
                  'deployment': 'not deployed; 2D tests do not prove Webots performance'}
    (args.output/'comparison.json').write_text(json.dumps(comparison, indent=2)+'\n')
    print(json.dumps({k:v for k,v in comparison.items() if k not in ('model', 'pairs')}), flush=True)
    env.close()


if __name__ == '__main__':
    main()
