#!/usr/bin/env python3
"""Continue SAC training for centering and bends; keep live deployment untouched."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import shutil
import sys
import time
import zipfile

import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import DummyVecEnv

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from route_sac import Policy
from sac_training.environment import ArenaEnv
from sac_training.train import evaluate, export
from sac_training.behavior_eval import evaluate_behavior, compare, rank


def write(path, value):
    path.write_text(json.dumps(value, indent=2)+'\n')


def brief(report):
    return {k:v for k,v in report.items() if k!='records'}


class Checkpoint(BaseCallback):
    def __init__(self, root, footprint, provenance, interval, baseline, general, expanded=False, retention=None):
        super().__init__()
        self.root, self.footprint, self.provenance = root, footprint, provenance
        self.interval = interval
        self.next_eval = interval
        self.last_progress = 0
        self.started = time.monotonic()
        self.best_rank = self.score(baseline, general)
        self.best = None
        self.history = []
        self.general_baseline = general
        self.behavior_baseline = baseline
        self.expanded = expanded
        self.retention = retention
        self.last_retention = 0

    @staticmethod
    def score(special, general):
        a = rank(special)
        return (*a[:2], round((1-general['success_rate'])*general['episodes']), *a[2:])

    def assess(self):
        directory = self.root/'checkpoints'/f'step-{self.num_timesteps}'
        directory.mkdir(parents=True)
        manifest = export(self.model, directory/'candidate', self.footprint,
                          {**self.provenance, 'training_steps': self.num_timesteps})
        policy = Policy(directory/'candidate/actor.npz')
        special = evaluate_behavior(policy, self.footprint['radius_m'], seed=13200, per_family=6, expanded=self.expanded)
        general = evaluate(lambda o: policy.predict(o)/[3.,3.,1.5], self.footprint['radius_m'])
        self.model.save(directory/'policy')
        write(directory/'behavior.json', special)
        write(directory/'general.json', general)
        score = self.score(special, general)
        preserves_general = (general['success_rate']>=self.general_baseline['success_rate'] and
                             general['collision_rate']<=self.general_baseline['collision_rate'])
        if self.expanded:
            # Empty-space navigation must not be sacrificed to obstacle rewards.
            old = self.behavior_baseline['families']['open_goal']
            new = special['families']['open_goal']
            preserves_general = preserves_general and new['completed']>=old['completed'] and new['collisions']<=old['collisions']
        if preserves_general and score<self.best_rank:
            self.best_rank, self.best = score, directory
        item = {'steps': self.num_timesteps, 'wall_s': time.monotonic()-self.started,
                'special': brief(special), 'general': brief(general), 'best': str(self.best),
                'preserves_general':preserves_general, 'rank': score, 'model_sha256': manifest['actor_sha256']}
        self.history.append(item)
        write(self.root/'evaluations.json', self.history)
        print(json.dumps(item), flush=True)

    def _on_step(self):
        if self.retention is not None and self.num_timesteps-self.last_retention>=32:
            self.retention.step(self.model)
            self.last_retention=self.num_timesteps
        if self.num_timesteps<40000:
            difficulty = .3+.7*self.num_timesteps/40000
            self.training_env.set_attr('behavior_difficulty', difficulty)
        if self.num_timesteps-self.last_progress>=10000:
            self.last_progress = self.num_timesteps
            value = {'steps': self.num_timesteps, 'wall_s': time.monotonic()-self.started}
            write(self.root/'progress.json', value)
            print(json.dumps(value), flush=True)
        if self.num_timesteps>=self.next_eval:
            self.assess()
            self.next_eval += self.interval
        return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--footprint', type=Path, required=True)
    parser.add_argument('--resume-policy', type=Path, required=True)
    parser.add_argument('--reference-model', type=Path, required=True)
    parser.add_argument('--initial-model', type=Path, help='Actor corresponding to resume-policy, if different from reference')
    parser.add_argument('--behavior-probability', type=float, default=.55)
    parser.add_argument('--incoming-curriculum', action='store_true')
    parser.add_argument('--expanded-passages', action='store_true')
    parser.add_argument('--retention-anchors', type=Path, help='Training-only successful parent observations/actions')
    parser.add_argument('--steps', type=int, default=200000)
    parser.add_argument('--eval-interval', type=int, default=40000)
    parser.add_argument('--device', default='cuda')
    parser.add_argument('--seed', type=int, default=37)
    parser.add_argument('--learning-rate',type=float,default=1e-4)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    footprint = json.loads(args.footprint.read_text())
    reference = Policy(args.reference_model)
    torch.set_num_threads(2)
    vector = DummyVecEnv([lambda: ArenaEnv(radius=footprint['radius_m'], behavior=True, behavior_probability=args.behavior_probability,
                                         incoming_curriculum=args.incoming_curriculum, expanded_passages=args.expanded_passages) for _ in range(8)])
    model = SAC('MlpPolicy', vector, device=args.device, seed=args.seed,
                policy_kwargs={'net_arch':[256,256]}, learning_rate=args.learning_rate,
                buffer_size=200000, learning_starts=3000, batch_size=256,
                train_freq=1, gradient_steps=1, ent_coef='auto_0.005', verbose=0)
    checkpoint = zipfile.ZipFile(args.resume_policy)
    state = torch.load(io.BytesIO(checkpoint.read('policy.pth')), map_location='cpu', weights_only=True)
    model.policy.load_state_dict(state, strict=True)
    # Ensure transfer corresponds to the reference actually used by the operator.
    initial_model = args.initial_model or args.reference_model
    with np.load(initial_model, allow_pickle=False) as artifact:
        for key in artifact.files:
            np.testing.assert_array_equal(state[key].numpy(), artifact[key])
    provenance = {'training_profile':'finite_asymmetric_passages_and_open_goals' if args.expanded_passages else ('corridor_center_and_turn_braking_v3_incoming' if args.incoming_curriculum else 'corridor_center_and_turn_braking_v2_preserve_general'),
                  'parent_actor_sha256':Policy(initial_model).sha256, 'reference_actor_sha256':reference.sha256, 'training_seed':args.seed,
                  'initialization':'validated parent policy tensors, fresh optimizer/replay; same 16D inputs and action units',
                  'source_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
                                   [Path(__file__),Path(__file__).with_name('environment.py'),Path(__file__).with_name('behavior.py')]}}
    retention=None
    if args.retention_anchors:
        from sac_training.retention import Retention
        retention=Retention(args.retention_anchors,args.seed+1)
        provenance['retention_anchors_sha256']=hashlib.sha256(args.retention_anchors.read_bytes()).hexdigest()
        provenance['retention_source_sha256']=hashlib.sha256(Path(__file__).with_name('retention.py').read_bytes()).hexdigest()
    configuration = {**vars(args), 'footprint':footprint, **provenance}
    write(args.output/'configuration.json', {k:str(v) if isinstance(v, Path) else v for k,v in configuration.items()})
    baseline = evaluate_behavior(reference, footprint['radius_m'], seed=13200, per_family=6, expanded=args.expanded_passages)
    general = evaluate(lambda o:reference.predict(o)/[3.,3.,1.5], footprint['radius_m'])
    write(args.output/'baseline-behavior.json', baseline)
    write(args.output/'baseline-general.json', general)
    print(json.dumps({'baseline_behavior':brief(baseline),'baseline_general':brief(general)}), flush=True)
    callback = Checkpoint(args.output, footprint, provenance, args.eval_interval, baseline, general, args.expanded_passages,retention)
    model.learn(total_timesteps=args.steps, callback=callback, reset_num_timesteps=True)
    model.save(args.output/'final-policy')
    if not callback.history or callback.history[-1]['steps']!=model.num_timesteps:
        callback.assess()
    if callback.best is None:
        write(args.output/'result.json', {'improved':False,'reason':'No checkpoint beat the current model on development ranking'})
    else:
        shutil.copytree(callback.best/'candidate', args.output/'candidate')
        shutil.copy2(callback.best/'policy.zip', args.output/'stage-3mps.zip')
        special = json.loads((callback.best/'behavior.json').read_text())
        write(args.output/'candidate-behavior.json', special)
        result = {'improved':True, 'selected':str(callback.best), 'steps_executed':model.num_timesteps,
                  'baseline':brief(baseline), 'candidate':brief(special), **compare(baseline,special),
                  'live_deployment':'unchanged; separate candidate only'}
        write(args.output/'result.json', result)
        print(json.dumps({k:v for k,v in result.items() if k!='pairs'}), flush=True)
    vector.close()


if __name__ == '__main__':
    main()
