"""Select on development tasks, preserving empty-space and learned corridor skills."""
import argparse
import json
from pathlib import Path
import shutil
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from sac_training.behavior import BASE_FAMILIES
from sac_training.behavior_eval import rank


def eligible(special,general,baseline,baseline_general):
    if general['success_rate']<baseline_general['success_rate'] or general['collision_rate']>baseline_general['collision_rate']:
        return False
    if special['collision_rate']>baseline['collision_rate']:
        return False
    for family in BASE_FAMILIES+['open_goal']:
        old,new=baseline['families'][family],special['families'][family]
        if new['completed']<old['completed'] or new['collisions']>old['collisions']:
            return False
    return True


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    read=lambda path:json.loads(path.read_text())
    baseline=read(args.run/'baseline-behavior.json')
    base_general=read(args.run/'baseline-general.json')
    results=[]
    for directory in sorted((args.run/'checkpoints').iterdir()):
        special=read(directory/'behavior.json'); general=read(directory/'general.json')
        results.append({'directory':str(directory),'eligible':eligible(special,general,baseline,base_general),
                        'rank':rank(special),'success_rate':special['success_rate'],'collision_rate':special['collision_rate']})
    choices=[x for x in results if x['eligible'] and tuple(x['rank'])<rank(baseline)]
    selected=min(choices,key=lambda x:x['rank']) if choices else None
    (args.output/'selection.json').write_text(json.dumps({'candidates':results,'selected':selected,
        'scope':'development seed13200 only; collision count cannot increase, original corridor and empty-goal completion cannot regress; final seeds17200/18300 unused'},indent=2)+'\n')
    if selected:
        source=Path(selected['directory'])
        shutil.copytree(source/'candidate',args.output/'candidate')
        shutil.copy2(source/'policy.zip',args.output/'policy.zip')
        shutil.copy2(source/'behavior.json',args.output/'development.json')
        shutil.copy2(source/'general.json',args.output/'general-development.json')
    print(json.dumps({'selected':selected}))


if __name__=='__main__':main()
