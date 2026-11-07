"""Verificação dos arquivos efetivamente gravados; sem importar o controlador."""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import math

REPO = Path(__file__).resolve().parents[3]
SELECTION = REPO/'evidencias/nav2/selecionado.json'


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--run', type=Path)
    p.add_argument('--select', action='store_true')
    p.add_argument('--check-only', action='store_true')
    args = p.parse_args()
    if args.run:
        run = args.run.resolve()
    else:
        run = REPO/json.loads(SELECTION.read_text(encoding='utf-8'))['run']
    run.relative_to(REPO)
    result = json.loads((run/'mission_result.json').read_text(encoding='utf-8'))
    execution = json.loads((run/'execution.json').read_text(encoding='utf-8'))
    events = [json.loads(x) for x in (run/'events.jsonl').read_text(encoding='utf-8').splitlines() if x.strip()]
    with (run/'odometry.csv').open(encoding='utf-8',newline='') as f:
        odom = list(csv.DictReader(f))
    with (run/'truth.csv').open(encoding='utf-8',newline='') as f:
        truth = list(csv.DictReader(f))
    checks = []

    def check(name, passed):
        checks.append({'name': name, 'passed': bool(passed)})

    sends = [e for e in events if e['event']=='goal_sent']
    accepts = [e for e in events if e['event']=='goal_accepted']
    terminals = [e for e in events if e['event']=='goal_result']
    check('exactly_four_goals_sent_in_order',[e['index'] for e in sends]==[0,1,2,3])
    check('exactly_four_goals_accepted',[e['index'] for e in accepts]==[0,1,2,3])
    check('exactly_four_successful_results',[e['index'] for e in terminals]==[0,1,2,3] and all(e['action_status']==4 for e in terminals))
    check('one_goal_at_a_time',len(terminals)==4 and all(terminals[i]['wall_elapsed_s']<sends[i+1]['wall_elapsed_s'] for i in range(3)))
    check('fresh_localization_for_every_arrival',len(result['goals'])==4 and all(g['pose_fresh'] for g in result['goals']))
    calculated = [math.dist(g['pose_map_from_odom'][:2],g['target'][:2]) for g in result['goals']]
    reference = [math.dist(g['truth_world'][:2],g['target'][:2]) if g['truth_world'] else float('inf') for g in result['goals']]
    tolerance = result['config']['arrival_tolerance_m']
    check('four_measured_arrivals_within_configured_tolerance',len(calculated)==4 and all(d<=tolerance for d in calculated))
    check('recorded_localization_errors_recalculate',all(abs(d-g['distance_m'])<1e-9 for d,g in zip(calculated,result['goals'])))
    check('independent_gazebo_poses_available',len(reference)==4 and all(math.isfinite(x) for x in reference) and len(truth)>500)
    check('independent_gazebo_errors_recalculate',all(g['truth_distance_m'] is not None and abs(d-g['truth_distance_m'])<1e-9 for d,g in zip(reference,result['goals'])))
    check('independent_gazebo_arrivals_within_same_tolerance',all(d<=tolerance for d in reference))
    check('independent_pose_is_recent',all(g.get('truth_age_wall_s') is not None and g['truth_age_wall_s']<.5 for g in result['goals']))
    check('odometry_recorded_during_motion',len(odom)>500 and len({(r['map_x'],r['map_y']) for r in odom})>100)
    times = [float(r['sim_s']) for r in odom]
    check('odometry_timestamps_strictly_increase',all(b>a for a,b in zip(times,times[1:])))
    check('executor_and_mission_agree',execution.get('mission_exit_code')==0 and result['all_passed'] and result['failure'] is None)
    check('owned_process_groups_closed',bool(execution['cleanup']) and all(r['process_group_absent'] for r in execution['cleanup']))
    check('mission_success_event_present',sum(e['event']=='mission_succeeded' for e in events)==1 and not any(e['event']=='mission_failed' for e in events))
    files = ['mission_result.json','execution.json','events.jsonl','odometry.csv','truth.csv']
    hashes = {f:hashlib.sha256((run/f).read_bytes()).hexdigest() for f in files}
    if SELECTION.exists() and not args.run:
        saved = json.loads(SELECTION.read_text(encoding='utf-8'))
        check('selected_evidence_hashes_match',saved['source_sha256']==hashes)
    report = {'all_passed':all(c['passed'] for c in checks),'checks':checks,'run':run.relative_to(REPO).as_posix(),
              'distance_m_recalculated':calculated,'gazebo_distance_m_recalculated':reference,
              'tolerance_m':tolerance,'odom_samples':len(odom),'truth_samples':len(truth),'source_sha256':hashes,
              'method':'Re-read raw event order, CSV and JSON; recompute XY distances independently; no simulator execution or controller imports.'}
    if not args.check_only:
        (run/'verification.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
        if args.select and report['all_passed']:
            SELECTION.write_text(json.dumps({'run':report['run'],'source_sha256':hashes,'selection_reason':
                'Completed four-goal mission with independent Gazebo reference and all acceptance checks passed.'},indent=2)+'\n',encoding='utf-8')
    print(json.dumps({'all_passed':report['all_passed'],'checks':len(checks),'failed':[c for c in checks if not c['passed']],
                      'run':report['run'],'odom_errors_m':calculated,'gazebo_errors_m':reference},indent=2))
    return 0 if report['all_passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
