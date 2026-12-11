"""Training-only rehearsal of a frozen parent's successful navigation behavior."""
import argparse
from pathlib import Path
import sys
import numpy as np


class Retention:
    def __init__(self, path, seed):
        with np.load(path, allow_pickle=False) as data:
            self.observations = data['observations'].copy()
            self.actions = data['actions'].copy()
        n = len(self.observations)
        if (not n or self.observations.shape != (n,16) or self.actions.shape != (n,3)
                or not np.isfinite(self.observations).all() or not np.isfinite(self.actions).all()
                or np.max(np.abs(self.actions))>1.00001):
            raise ValueError('Invalid retention observations/actions')
        self.rng = np.random.default_rng(seed)

    def step(self, model):
        import torch
        index = self.rng.integers(len(self.observations),size=256)
        x = torch.as_tensor(self.observations[index],dtype=torch.float32,device=model.device)
        y = torch.as_tensor(self.actions[index],dtype=torch.float32,device=model.device)
        with torch.enable_grad():
            model.actor.optimizer.zero_grad()
            loss = torch.nn.functional.mse_loss(model.actor(x,deterministic=True),y)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.actor.parameters(),10.)
            model.actor.optimizer.step()
        return float(loss.detach().cpu())


def main():
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    from route_sac import Policy
    from sac_training.behavior import corridor_case, BASE_FAMILIES
    from sac_training.environment import ArenaEnv
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference-model',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seed',type=int,default=27200)
    args=parser.parse_args()
    if args.output.exists(): raise FileExistsError(args.output)
    teacher=Policy(args.reference_model)
    rng=np.random.default_rng(args.seed)
    observations,actions=[],[]
    completed=0
    for index in range(120):
        # New training seeds only; never copy held-out test trajectories.
        family=(BASE_FAMILIES+['open_goal',None])[index%5]
        case=corridor_case(rng,family=family) if family else None
        env=ArenaEnv(case=case,randomize=True)
        observation,_=env.reset(seed=args.seed+index)
        episode=[]
        for _ in range(800):
            action=teacher.predict(observation)/[3.,3.,1.5]
            episode.append((observation.copy(),action.copy()))
            observation,_,done,timeout,info=env.step(action)
            if done or timeout: break
        if info['is_success']:
            completed+=1
            # Limit near-duplicate observations without selecting favorable test results.
            for x,y in episode[::3]: observations.append(x); actions.append(y)
    np.savez_compressed(args.output,observations=np.array(observations,dtype=np.float32),
                        actions=np.array(actions,dtype=np.float32))
    print({'episodes':120,'completed':completed,'observations':len(observations),
           'seed':args.seed,'teacher_sha256':teacher.sha256})


if __name__=='__main__': main()
