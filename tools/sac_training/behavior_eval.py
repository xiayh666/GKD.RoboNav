"""Same-task comparisons of wall clearance, centering and cornering behavior."""
import sys
from pathlib import Path
if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from sac_training.behavior import corridor_case, BASE_FAMILIES, PASSAGE_FAMILIES
from sac_training.environment import ArenaEnv


def evaluate_behavior(policy, radius=.312, seed=13200, per_family=6, expanded=False):
    records = []
    for family in BASE_FAMILIES+(PASSAGE_FAMILIES if expanded else []):
        for i in range(per_family):
            case = corridor_case(np.random.default_rng(seed+i), radius, family=family)
            env = ArenaEnv(radius=radius, case=case, randomize=i%3!=0)
            observation, _ = env.reset(seed=seed+1000+i)
            initial_observation = observation.tolist()
            for _ in range(800):
                observation, _, done, timeout, info = env.step(policy.predict(observation)/[3., 3., 1.5])
                if done or timeout:
                    break
            records.append({'case': family, 'variant': i, 'seed': seed+i, **info,
                            'trajectory': env.trajectory, 'world': case['world'], 'start': case['start'],
                            'route': case['route'], 'centerline': case.get('centerline'), 'half_width': case.get('half_width'),
                            'initial_goal_distance_m':float(np.linalg.norm(np.array(case['route'][-1])-case['start'])),
                            'initial_yaw':case['yaw'], 'initial_observation':initial_observation})
    return summarize(records)


def summarize(records):
    successful = [r for r in records if r['is_success']]
    def mean(rows, key):
        values = [r[key] for r in rows if r.get(key) is not None]
        return float(np.mean(values)) if values else None
    groups = {}
    for family in dict.fromkeys(r['case'] for r in records):
        group = [r for r in records if r['case']==family]
        completed = [r for r in group if r['is_success']]
        groups[family] = {'episodes': len(group), 'completed': len(completed),
                          'collisions': sum(r['collision'] for r in group),
                          'timeouts':sum(not r['is_success'] and not r['collision'] for r in group),
                          'mean_center_offset': mean(completed, 'mean_center_offset'),
                          'mean_center_offset_m': mean(completed, 'mean_center_offset_m'),
                          'edge_time_fraction': mean(completed, 'edge_time_fraction'),
                          'mean_time_s': mean(completed, 'time_s')}
        if family=='open_goal' and all('initial_goal_distance_m' in r for r in group):
            bands={}
            for label,low,high in [('near',0.,1.5),('medium',1.5,4.),('far',4.,float('inf'))]:
                subset=[r for r in group if low<=r['initial_goal_distance_m']<high]
                bands[label]={'episodes':len(subset),'completed':sum(r['is_success'] for r in subset),
                              'collisions':sum(r['collision'] for r in subset),
                              'mean_time_s':mean([r for r in subset if r['is_success']],'time_s')}
            groups[family]['distance_bands']=bands
    return {'episodes': len(records), 'success_rate': len(successful)/len(records),
            'collision_rate': sum(r['collision'] for r in records)/len(records),
            'successful_mean_time_s': mean(successful, 'time_s'),
            'peak_speed_mps': max(r['max_speed_mps'] for r in records),
            'mean_center_offset': mean(successful, 'mean_center_offset'),
            'mean_center_offset_m': mean(successful, 'mean_center_offset_m'),
            'edge_time_fraction': mean(successful, 'edge_time_fraction'),
            'families': groups, 'records': records}


def rank(report):
    # Completion and contact take precedence, then favor the center, then efficiency.
    return (round((1-report['success_rate'])*report['episodes']),
            round(report['collision_rate']*report['episodes']),
            report['mean_center_offset'] if report['mean_center_offset'] is not None else 99.,
            report['successful_mean_time_s'] if report['successful_mean_time_s'] is not None else 999.)


def compare(baseline, candidate):
    pairs = []
    for a,b in zip(baseline['records'], candidate['records']):
        if (a['case'],a['variant'])!=(b['case'],b['variant']):
            raise ValueError('Evaluation tasks differ')
        if a['is_success'] and b['is_success']:
            pairs.append({'case': a['case'], 'variant': a['variant'],
                          'baseline_offset_m': a.get('mean_center_offset_m'), 'candidate_offset_m': b.get('mean_center_offset_m'),
                          'baseline_edge_fraction': a.get('edge_time_fraction'), 'candidate_edge_fraction': b.get('edge_time_fraction'),
                          'baseline_time_s': a['time_s'], 'candidate_time_s': b['time_s']})
    def mean(key):
        values = [p[key] for p in pairs if p.get(key) is not None]
        return float(np.mean(values)) if values else None
    return {'paired_successes': len(pairs), 'paired_center_offset_m': [mean('baseline_offset_m'), mean('candidate_offset_m')],
            'paired_edge_fraction': [mean('baseline_edge_fraction'), mean('candidate_edge_fraction')],
            'paired_time_s': [mean('baseline_time_s'), mean('candidate_time_s')], 'pairs': pairs}


def main():
    import argparse
    import json
    from pathlib import Path
    from route_sac import Policy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference-model', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=14200)
    parser.add_argument('--per-family', type=int, default=20)
    parser.add_argument('--expanded-passages', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads(args.model.with_name('manifest.json').read_text())
    baseline = evaluate_behavior(Policy(args.reference_model), manifest['training_robot_radius_m'], args.seed, args.per_family, args.expanded_passages)
    candidate = evaluate_behavior(Policy(args.model), manifest['training_robot_radius_m'], args.seed, args.per_family, args.expanded_passages)
    for name, value in [('baseline',baseline),('candidate',candidate)]:
        (args.output/(name+'.json')).write_text(json.dumps(value)+'\n')
    summary = {'baseline':{k:v for k,v in baseline.items() if k!='records'},
               'candidate':{k:v for k,v in candidate.items() if k!='records'},
               **compare(baseline,candidate), 'seed':args.seed, 'model_sha256':manifest['actor_sha256'],
               'scope':'New seeded corridor geometry/offset/yaw/dynamics tests; 2D only, not Webots validation'}
    (args.output/'comparison.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k!='pairs'}))


if __name__ == '__main__':
    main()
