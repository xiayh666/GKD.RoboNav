#!/usr/bin/env python3
"""Choose on known development cases; reserve fresh seeds for the final test."""
import argparse
import json
from pathlib import Path
import shutil
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from route_sac import Policy
from sac_training.behavior_eval import evaluate_behavior


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parent',type=Path,required=True)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    parent_choice=Path(json.loads((args.parent/'result.json').read_text())['selected'])
    candidates=[parent_choice]
    for evaluation in json.loads((args.run/'evaluations.json').read_text()):
        if evaluation['preserves_general']:
            candidates.append(args.run/'checkpoints'/f"step-{evaluation['steps']}")
    reference=json.loads((args.run/'baseline-general.json').read_text())
    results=[]
    for index,directory in enumerate(candidates):
        full=json.loads((directory/'behavior.json').read_text())
        general=json.loads((directory/'general.json').read_text())
        if full['families']['center_straight']['mean_center_offset_m']>.07:
            continue
        if general['success_rate']<reference['success_rate'] or general['collision_rate']>reference['collision_rate']:
            continue
        policy=Policy(directory/'candidate/actor.npz')
        validation=evaluate_behavior(policy,seed=14200,per_family=20)
        (args.output/f'validation-{index}.json').write_text(json.dumps(validation)+'\n')
        failures=lambda r:round((1-r['success_rate'])*r['episodes'])
        collisions=lambda r:round(r['collision_rate']*r['episodes'])
        score=(failures(full)+failures(validation),collisions(full)+collisions(validation),
               failures(general),validation['mean_center_offset'],validation['successful_mean_time_s'])
        result={'directory':str(directory),'score':score,'model_sha256':policy.sha256,
                'development':{k:v for k,v in full.items() if k!='records'},
                'validation':{k:v for k,v in validation.items() if k!='records'},
                'general':{k:v for k,v in general.items() if k!='records'},'validation_file':f'validation-{index}.json'}
        results.append(result)
        print(json.dumps(result),flush=True)
    if not results:
        raise RuntimeError('No candidate preserves general tasks and improves centering')
    best=min(results,key=lambda r:r['score'])
    source=Path(best['directory'])
    shutil.copytree(source/'candidate',args.output/'candidate')
    shutil.copy2(source/'policy.zip',args.output/'stage-3mps.zip')
    shutil.copy2(source/'behavior.json',args.output/'development.json')
    shutil.copy2(source/'general.json',args.output/'general-development.json')
    (args.output/'selection.json').write_text(json.dumps({'candidates':results,'selected':best,
        'criterion':'Known development seeds13200+14200 only; legacy non-regression and straight offset<7cm; final seed15200 not used'},indent=2)+'\n')
    print(json.dumps({'selected':best['directory'],'score':best['score']}),flush=True)


if __name__=='__main__':
    main()
