#!/usr/bin/env python3
"""Independent, read-only TF audit; stdlib only, never imports executor code.

Writes AUDITORIA_INDEPENDENTE.json next to this script. Reconstructs every
transform with 4x4 matrices from observed Gazebo poses and offsets transcribed
from the inspected class slides. Does not run ROS, Gazebo, or any subprocess.
"""
from pathlib import Path
import csv
import hashlib
import itertools
import json
import math
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
OFFSETS = {
    'base_footprint': [0., 0., -.16],
    'lidar_link': [0., 0., .20],
    'wheel_fl_link': [.18, .14, -.03],
    'wheel_fr_link': [.18, -.14, -.03],
    'wheel_rl_link': [-.18, .14, -.03],
    'wheel_rr_link': [-.18, -.14, -.03],
}
FRAMES = ['world', 'base_link'] + list(OFFSETS)
TOL = 1e-9


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def read_jsonl(path):
    return [json.loads(s) for s in path.read_text(encoding='utf-8-sig').splitlines() if s]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ns(stamp):
    return stamp['sec'] * 10**9 + stamp['nanosec']


def eye():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def matrix(t, q=(0., 0., 0., 1.)):
    x, y, z, w = q
    return [
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), t[0]],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), t[1]],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), t[2]],
        [0., 0., 0., 1.],
    ]


def tf_matrix(t):
    return matrix(t['translation'], t['quaternion_xyzw'])


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def inv(a):
    out = eye()
    for i in range(3):
        for j in range(3):
            out[i][j] = a[j][i]
        out[i][3] = -sum(a[k][i]*a[k][3] for k in range(3))
    return out


def point(a, p):
    return [sum(a[i][k]*p[k] for k in range(3)) + a[i][3] for i in range(3)]


def err(a, b):
    return max(abs(a[i][j]-b[i][j]) for i in range(4) for j in range(4))


def translation_error(a, b):
    return math.dist([a[i][3] for i in range(3)], [b[i][3] for i in range(3)])


def rotation_error(a, b):
    return max(abs(a[i][j]-b[i][j]) for i in range(3) for j in range(3))


def determinant(a):
    return (a[0][0]*(a[1][1]*a[2][2]-a[1][2]*a[2][1])
            - a[0][1]*(a[1][0]*a[2][2]-a[1][2]*a[2][0])
            + a[0][2]*(a[1][0]*a[2][1]-a[1][1]*a[2][0]))


def proper(t):
    values = t['translation'] + t['quaternion_xyzw']
    a = tf_matrix(t)
    return (all(math.isfinite(v) for v in values)
            and abs(sum(v*v for v in t['quaternion_xyzw'])-1) <= TOL
            and abs(determinant(a)-1) <= TOL
            and err(mul(a, inv(a)), eye()) <= TOL)


def main():
    selected = read_json(ROOT/'resultados/selected_run.json')
    attempt, capture, sdf_path = [ROOT/selected[k] for k in ['folder', 'captures', 'sdf']]
    for path in [attempt, capture, sdf_path]:
        path.resolve().relative_to(ROOT)
    checks = []

    def check(name, passed, detail=None):
        row = {'name': name, 'passed': bool(passed)}
        if detail is not None:
            row['detail'] = detail
        checks.append(row)

    summary = read_json(capture/'summary.json')
    poses = read_json(capture/'poses_testadas.json')
    lookups = read_json(capture/'lookups.json')
    late = read_json(capture/'late_static_subscriber.json')
    execution = read_json(attempt/'execution.json')
    observed = read_jsonl(capture/'observed_poses.jsonl')
    dynamic = read_jsonl(capture/'tf_messages.jsonl')
    static = read_jsonl(capture/'tf_static_messages.jsonl')
    clocks = read_jsonl(capture/'clock.jsonl')
    csv_rows = list(csv.DictReader((capture/'lookups.csv').open(encoding='utf-8', newline='')))
    observed_tf = [t for batch in observed for t in batch['transforms']]
    dynamic_tf = [t for batch in dynamic for t in batch['transforms']]
    static_tf = [t for batch in static for t in batch['transforms']]
    model_poses = {ns(t['header']['stamp']): t for t in observed_tf if t['child_frame_id'] == 'tf_demo_robot'}
    dynamics_by_ns = {ns(t['header']['stamp']): t for t in dynamic_tf}
    clock_values = [ns(c['clock']) for c in clocks]
    clock_set = set(clock_values)
    hashes = {}
    for path in sorted(attempt.rglob('*')):
        if path.is_file() and '__pycache__' not in path.parts:
            hashes[path.relative_to(ROOT).as_posix()] = digest(path)
    for path in sorted((ROOT/'fontes').glob('*')):
        if path.is_file():
            hashes[path.relative_to(ROOT).as_posix()] = digest(path)
    hashes['resultados/selected_run.json'] = digest(ROOT/'resultados/selected_run.json')

    check('execution_completed', execution.get('result_code') == 0 and execution.get('experiment_exit_code') == 0)
    check('world_hash', digest(sdf_path) == execution['world_sha256'])
    snapshot_checks = {name: digest(attempt/'scripts'/name) == sha for name, sha in execution['snapshot_hashes'].items()}
    check('executed_snapshot_hashes', all(snapshot_checks.values()), snapshot_checks)
    copy_checks = {p.name: digest(p) == digest(ROOT/'resultados'/p.name)
                   for p in capture.glob('*') if p.suffix in ('.json', '.csv')}
    check('result_copies_byte_identical', all(copy_checks.values()), copy_checks)

    model = ET.parse(sdf_path).getroot().find('world/model')
    links = {p.attrib['name']: p for p in model.findall('link')}
    joints = model.findall('joint')
    sdf_offset_checks = {}
    for name, xyz in OFFSETS.items():
        p = links[name].find('pose')
        sdf_offset_checks[name] = p.attrib.get('relative_to') == 'base_link' and [float(v) for v in p.text.split()] == xyz + [0., 0., 0.]
    check('sdf_exact_enunciado_offsets', all(sdf_offset_checks.values()), sdf_offset_checks)
    check('sdf_model_base_coincident', model.attrib.get('canonical_link') == 'base_link'
          and [float(v) for v in links['base_link'].findtext('pose').split()] == [0.]*6)
    check('sdf_initial_pose', [float(v) for v in model.findtext('pose').split()] == [0.,0.,.16,0.,0.,0.])
    check('sdf_seven_links', set(links) == set(FRAMES)-{'world'} and len(model.findall('link')) == 7)
    check('sdf_six_fixed_joints', len(joints) == 6 and {p.findtext('child') for p in joints} == set(OFFSETS)
          and all(p.attrib['type'] == 'fixed' and p.findtext('parent') == 'base_link' for p in joints))
    check('sdf_static_representation', model.findtext('static') == 'true' and not model.findall('.//sensor') and not model.findall('.//collision'))
    visual_checks = {}
    for name in OFFSETS:
        if name.startswith('wheel_'):
            visual = links[name].find('visual')
            visual_checks[name] = abs(float(visual.findtext('pose').split()[3])-math.pi/2) < TOL
    check('wheel_visual_rotation_not_link_rotation', all(visual_checks.values()))

    static_by_child = {t['child_frame_id']: t for t in static_tf}
    check('one_static_message_six_transforms', len(static) == 1 and len(static_tf) == 6
          and summary['static_send_count'] == 1 and set(static_by_child) == set(OFFSETS))
    check('static_values_match_slides', all(t['header']['frame_id'] == 'base_link'
          and err(tf_matrix(t), matrix(OFFSETS[name])) <= TOL for name,t in static_by_child.items()))
    check('dynamic_only_world_to_base', all(t['header']['frame_id'] == 'world' and t['child_frame_id'] == 'base_link' for t in dynamic_tf))
    parent = {t['child_frame_id']:t['header']['frame_id'] for t in static_tf + dynamic_tf}
    edges = {(t['header']['frame_id'],t['child_frame_id']) for t in static_tf+dynamic_tf}
    expected_edges = {('world','base_link')} | {('base_link',name) for name in OFFSETS}
    check('tree_eight_frames_seven_edges', edges == expected_edges and set(parent) == set(FRAMES)-{'world'})
    check('one_parent_no_cycle', all(len({a for a,b in edges if b == child}) == 1 for child in parent)
          and all(parent.get(parent.get(child)) in (None,'world') for child in parent))
    check('dynamic_capture_count_complete', len(dynamic_tf) == summary['dynamic_send_count'])
    check('raw_poses_present', len(model_poses) >= summary['dynamic_send_count'] and all(len(b['transforms']) == 8 for b in observed))
    check('dynamic_stamps_unique', len(dynamic_tf) == len(dynamics_by_ns))
    check('dynamic_equal_observed_simulator', all(s in model_poses and err(tf_matrix(t),tf_matrix(model_poses[s])) <= TOL for s,t in dynamics_by_ns.items()))
    check('clock_monotone_simulated', len(clock_values)>0 and min(clock_values)>0 and all(a<=b for a,b in zip(clock_values,clock_values[1:])))
    check('dynamic_time_within_clock_observation', all(clock_values[0] <= s <= clock_values[-1] for s in dynamics_by_ns))
    check('all_transforms_finite_normalized_rigid', all(proper(t) for t in observed_tf + dynamic_tf + static_tf + [x['observed_transform'] for x in lookups]))

    raw_link_errors = []
    batch_geometry_ok = True
    for batch in observed:
        b = {t['child_frame_id']:t for t in batch['transforms']}
        expected_names = {'tf_demo_robot'} | {'tf_demo_robot/'+n for n in FRAMES if n!='world'}
        batch_geometry_ok &= set(b) == expected_names
        stamps = {ns(t['header']['stamp']) for t in batch['transforms']}
        batch_geometry_ok &= len(stamps) == 1
        for name,xyz in {'base_link':[0.,0.,0.], **OFFSETS}.items():
            t = b['tf_demo_robot/'+name]
            raw_link_errors.append(err(tf_matrix(t),matrix(xyz)))
            batch_geometry_ok &= t['header']['frame_id'] == 'tf_demo_robot'
        batch_geometry_ok &= b['tf_demo_robot']['header']['frame_id'] == 'tf_demo_world'
    check('all_raw_link_geometry_matches', batch_geometry_ok and max(raw_link_errors) <= TOL)

    late_transforms = late['messages'][0]['transforms']
    late_start = late['subscription_started_monotonic']
    late_time = late['messages'][0]['received_monotonic']
    check('late_subscriber_after_initial_static_reception', late_start > static[0]['received_monotonic'])
    check('late_subscriber_receives_original_six', late_transforms == static[0]['transforms'] and late_time >= late_start)
    check('late_subscriber_without_republication', late['static_send_count_at_delivery'] == 1 and len(static) == 1 and summary['static_send_count'] == 1)
    check('late_latency_recomputed', abs(late['latency_wall_s']-(late_time-late_start)) <= 1e-12)

    pair_set = set(itertools.permutations(FRAMES,2))
    check('three_distinct_pose_tests', len(poses) == 3 and len({tuple(p['observed_model']['translation']+p['observed_model']['quaternion_xyzw']) for p in poses}) == 3)
    check('168_queries_total', len(lookups) == 3*len(pair_set) == summary['lookups'])
    detail_rows, pose_details = [], []
    roundtrips, identities, compositions = [], [], []
    for pose in poses:
        name = pose['name']
        stamp = ns(pose['query_stamp'])
        base = tf_matrix(pose['observed_model'])
        expected = {'world': eye(), 'base_link': base}
        expected.update({child:mul(base,matrix(xyz)) for child,xyz in OFFSETS.items()})
        requested = matrix(pose['requested_position'],pose['requested_quaternion_xyzw'])
        check(name+': requested_pose_observed', err(base,requested) <= 1e-6 and pose['set_pose_response']=='data: true')
        raw_matches = [b for b in observed if b['transforms']==pose['observed_pose_batch']]
        check(name+': observation_is_raw', bool(raw_matches) and pose['observed_model'] == model_poses.get(stamp))
        check(name+': exact_clock_and_dynamic_sample', stamp in clock_set and stamp == ns(pose['clock_latest_at_query'])
              and stamp in dynamics_by_ns and err(tf_matrix(dynamics_by_ns[stamp]),base) <= TOL)
        rows = [x for x in lookups if x['pose_case']==name]
        transforms = {(x['target_frame'],x['source_frame']):tf_matrix(x['observed_transform']) for x in rows}
        check(name+': complete_ordered_pairs', len(rows)==56 and set(transforms)==pair_set)
        row_pass = []
        raw_b = {t['child_frame_id']:t for t in pose['observed_pose_batch']}
        global_link_errors = [err(mul(base,tf_matrix(raw_b['tf_demo_robot/'+n])),expected[n]) for n in OFFSETS]
        for row in rows:
            target, source = row['target_frame'], row['source_frame']
            actual = transforms[(target,source)]
            calculated = mul(inv(expected[target]),expected[source])
            trans_err = translation_error(actual,calculated)
            rot_err = rotation_error(actual,calculated)
            d = row['observed_transform']
            time_ok = (ns(row['query_stamp']) == ns(row['returned_stamp']) == ns(d['header']['stamp']) == stamp)
            ids_ok = d['header']['frame_id']==target and d['child_frame_id']==source
            ok = trans_err <= TOL and rot_err <= TOL and time_ok and ids_ok
            row_pass.append(ok)
            detail_rows.append({'pose':name,'target':target,'source':source,'translation_error_m':trans_err,'rotation_matrix_max_error':rot_err,'timestamps_exact':time_ok,'passed':ok})
            reverse = transforms[(source,target)]
            identities.append(err(mul(actual,reverse),eye()))
            p = [.37,-.23,.41]
            roundtrips.append(math.dist(point(reverse,point(actual,p)),p))
        check(name+': every_lookup_independent_algebra', all(row_pass))
        for a,b,c in itertools.permutations(FRAMES,3):
            compositions.append(err(mul(transforms[(a,b)],transforms[(b,c)]),transforms[(a,c)]))
        pose_details.append({'name':name,'simulation_stamp_ns':stamp,'lookups':len(rows),'observed_base_translation':pose['observed_model']['translation'],
                             'observed_base_quaternion_xyzw':pose['observed_model']['quaternion_xyzw'],
                             'world_origins':{n:[expected[n][i][3] for i in range(3)] for n in FRAMES},
                             'max_raw_global_link_error':max(global_link_errors),
                             'max_lookup_translation_error_m':max(r['translation_error_m'] for r in detail_rows if r['pose']==name),
                             'max_lookup_rotation_matrix_error':max(r['rotation_matrix_max_error'] for r in detail_rows if r['pose']==name)})
    check('168_inverse_products_identity', len(identities)==168 and max(identities)<=TOL)
    check('168_nonzero_point_roundtrips', len(roundtrips)==168 and max(roundtrips)<=TOL)
    check('1008_three_frame_compositions', len(compositions)==1008 and max(compositions)<=TOL)
    csv_ok = len(csv_rows) == len(lookups)
    for row,raw in zip(csv_rows,lookups):
        d = raw['observed_transform']
        csv_ok &= all(row[k]==raw[k] for k in ['pose_case','target_frame','source_frame'])
        csv_ok &= [float(row[k]) for k in ['x','y','z']] == d['translation']
        csv_ok &= [float(row[k]) for k in ['qx','qy','qz','qw']] == d['quaternion_xyzw']
        csv_ok &= int(row['stamp_sec'])==raw['query_stamp']['sec'] and int(row['stamp_nanosec'])==raw['query_stamp']['nanosec']
        csv_ok &= float(row['translation_error_m'])==raw['translation_error_m'] and float(row['rotation_error_rad'])==raw['rotation_error_rad']
        csv_ok &= row['passed']==str(raw['passed'])
    check('csv_consistent_with_json', csv_ok)
    check('executor_pass_count_consistent', summary['passed_lookups'] == sum(x['passed'] for x in detail_rows) == 168 and summary['all_passed'])

    history=[]
    for prior in sorted((ROOT/'attempts').iterdir()):
        if prior == attempt or not (prior/'captures/summary.json').exists():
            continue
        ps=read_json(prior/'captures/summary.json')
        raw=read_jsonl(prior/'captures/tf_messages.jsonl')
        history.append({'folder':prior.relative_to(ROOT).as_posix(),'declared_dynamic_sends':ps['dynamic_send_count'],
                        'captured_dynamic_transforms':sum(len(x['transforms']) for x in raw),
                        'lookups':ps['lookups'],'passed_lookups_reported_by_executor':ps['passed_lookups'],
                        'note':'Earlier attempt preserved; not the selected evidence.'})
    report={
        'audit_script':'audit_tf.py','independent_method':'4x4 matrix algebra; offsets transcribed from inspected slides; no executor modules imported',
        'selected_run':selected,'all_passed':all(x['passed'] for x in checks),'checks_passed':sum(x['passed'] for x in checks),'checks_total':len(checks),
        'check_count':len(checks),'failed_count':sum(not x['passed'] for x in checks),'checks':checks,
        'counts':{'poses':len(poses),'lookups':len(lookups),'frames':len(FRAMES),'edges':len(edges),'observed_pose_batches':len(observed),'clock_messages':len(clocks),
                  'static_messages':len(static),'static_transforms':len(static_tf),'dynamic_messages':len(dynamic),'dynamic_transforms':len(dynamic_tf),'dynamic_sends_reported':summary['dynamic_send_count'],
                  'pairwise_inverse_products':len(identities),'point_roundtrips':len(roundtrips),'three_frame_compositions':len(compositions)},
        'metrics':{'max_lookup_translation_error_m':max(x['translation_error_m'] for x in detail_rows),
                   'max_lookup_rotation_matrix_error':max(x['rotation_matrix_max_error'] for x in detail_rows),
                   'max_raw_link_matrix_error':max(raw_link_errors),'max_inverse_product_matrix_error':max(identities),
                   'max_nonzero_point_roundtrip_error_m':max(roundtrips),'max_three_frame_composition_matrix_error':max(compositions),
                   'late_subscriber_latency_wall_s':late_time-late_start,'late_subscription_after_first_static_reception_s':late_start-static[0]['received_monotonic'],
                   'clock_first_ns':clock_values[0],'clock_last_ns':clock_values[-1],
                   'observed_stamps_not_individually_captured_in_clock':sorted(set(model_poses)-clock_set)},
        'pose_results':pose_details,'lookup_results':detail_rows,'history':history,'source_sha256':hashes,
        'limitations':[
            'Static didactic model, no collision/sensor elements or moving wheel joints; no physical motion validation.',
            'Three poses were imposed by a service; no navigation, odometry or SLAM was performed.',
            'Only planar poses and yaw 0/90 degrees were exercised; interpolating across the imposed jump is not evidence of a physical path.',
            'Clock capture may omit intermediate ticks during blocking service calls; exact query timestamps are separately checked.',
            'Finite scenario checks validate numerical results at captured timestamps, not all possible configurations or operational safety.',
            'No new simulation or external process was executed by this audit; executor code and results were read only.'
        ]
    }
    (ROOT/'AUDITORIA_INDEPENDENTE.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'all_passed':report['all_passed'],'checks':f"{report['checks_passed']}/{report['checks_total']}",'counts':report['counts'],'metrics':report['metrics'],'failed_checks':[x for x in checks if not x['passed']]},indent=2))
    return 0 if report['all_passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
