"""Independent audit: stdlib only; does not import conversion or plotting code."""
import csv
import hashlib
import json
import math
import statistics
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

BASE = Path(__file__).resolve().parent
RAW = BASE / 'dados' / 'laserscan_gazebo_20scans.json'
SDF = BASE / 'capture' / 'lidar_pratica.sdf'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def q(values, fraction):
    values = sorted(values)
    pos = (len(values) - 1) * fraction
    lo, hi = math.floor(pos), math.ceil(pos)
    return values[lo] + (values[hi] - values[lo]) * (pos - lo)


def number(raw):
    if isinstance(raw, bool):
        raise ValueError('Boolean in measurement.')
    if isinstance(raw, (int, float)):
        return float(raw)
    return {'NaN': math.nan, 'Infinity': math.inf, '-Infinity': -math.inf}[raw]


def ray_box(angle, bounds):
    entry, leave = -math.inf, math.inf
    for direction, lower, upper in zip((math.cos(angle), math.sin(angle)), bounds[:2], bounds[2:]):
        if abs(direction) < 1e-14:
            if not lower <= 0 <= upper:
                return math.inf
            continue
        a, b = lower / direction, upper / direction
        entry = max(entry, min(a, b))
        leave = min(leave, max(a, b))
    return entry if entry >= 0 and leave >= entry else math.inf


def main():
    capture = json.loads(RAW.read_text(encoding='utf-8'))
    scans = capture['scans']
    root = ET.parse(SDF).getroot()
    world = root.find('world')
    sensor_model = world.find("model[@name='lidar_estatico']")
    sensor_pose = list(map(float, sensor_model.findtext('pose').split()))
    assert sensor_pose == [0, 0, .3, 0, 0, 0]
    assert sensor_model.findtext('static') == 'true'
    boxes = {}
    for model in world.findall('model'):
        box = model.find('link/collision/geometry/box')
        if box is None:
            continue
        pose = list(map(float, model.findtext('pose').split()))
        size = list(map(float, box.findtext('size').split()))
        assert pose[3:] == [0, 0, 0], 'Only unrotated boxes supported in this audit.'
        assert model.findtext('static') == 'true'
        assert pose[2] - size[2]/2 <= sensor_pose[2] <= pose[2] + size[2]/2
        boxes[model.attrib['name']] = [pose[0]-size[0]/2, pose[1]-size[1]/2,
                                     pose[0]+size[0]/2, pose[1]+size[1]/2]
    assert len(boxes) == 5
    per_scan, all_status, all_expected = [], Counter(), []
    times = []
    points = {}
    for si, scan in enumerate(scans):
        counts, residuals, geometric_hits = Counter(), [], Counter()
        mismatches = []
        endpoint = scan['angle_min'] + (len(scan['ranges'])-1)*scan['angle_increment']
        ts = scan['header']['stamp']
        times.append(ts['sec'] + ts['nanosec']/1e9)
        for bi, raw in enumerate(scan['ranges']):
            r = number(raw)
            theta = scan['angle_min'] + bi*scan['angle_increment']
            if math.isnan(r):
                status = 'nan'
            elif math.isinf(r):
                status = 'positive_infinity' if r > 0 else 'negative_infinity'
            elif r < scan['range_min']:
                status = 'below_range_min'
            elif r > scan['range_max']:
                status = 'above_range_max'
            else:
                status = 'valid'
                points[(si, bi)] = (r*math.cos(theta), r*math.sin(theta))
            counts[status] += 1
            distances = {name: ray_box(theta, bounds) for name, bounds in boxes.items()}
            nearest = min(distances, key=distances.get)
            expected = distances[nearest]
            expect_hit = scan['range_min'] <= expected <= scan['range_max']
            if expect_hit:
                geometric_hits[nearest] += 1
            if expect_hit != (status == 'valid'):
                mismatches.append({'beam':bi, 'expected_hit':expect_hit, 'actual_status':status})
            elif expect_hit:
                residuals.append(abs(r-expected))
        all_status.update(counts)
        all_expected.append(sum(geometric_hits.values()))
        per_scan.append({'scan_index':si, 'beams':len(scan['ranges']), 'counts':dict(counts),
                         'frame_id':scan['header']['frame_id'], 'stamp':ts,
                         'last_angle_minus_declared_max_rad':endpoint-scan['angle_max'],
                         'ideal_ray_box_hits':dict(geometric_hits),
                         'ideal_vs_measured_hit_mismatches':mismatches,
                         'range_residual_abs_m':{'n':len(residuals),
                              'median':statistics.median(residuals),
                              'p95_linear':q(residuals,.95), 'maximum':max(residuals)}})
    diffs = [b-a for a,b in zip(times,times[1:])]
    comparison = {'performed':False, 'reason':'Conversion CSV has not been produced yet.'}
    results = list(BASE.glob('*/all_beams.csv'))
    if len(results) == 1:
        with results[0].open(encoding='utf-8-sig',newline='') as fh:
            rows = list(csv.DictReader(fh))
        assert len(rows) == sum(len(s['ranges']) for s in scans)
        max_error = 0
        valid_count = 0
        seen = set()
        for row in rows:
            key = (int(row['scan_index']),int(row['beam_index']))
            assert key not in seen, 'Duplicate beam key in conversion CSV.'
            seen.add(key)
            source_scan = scans[key[0]]
            expected_angle = source_scan['angle_min'] + key[1]*source_scan['angle_increment']
            assert abs(float(row['angle_rad']) - expected_angle) <= 1e-12
            assert row['frame_id'] == source_scan['header']['frame_id']
            if key in points:
                assert row['status'] == 'valid'
                actual = (float(row['x_m']),float(row['y_m']))
                max_error = max(max_error, *(abs(a-b) for a,b in zip(actual,points[key])))
                valid_count += 1
            else:
                assert row['status'] != 'valid' and row['x_m'] == '' and row['y_m'] == ''
        assert seen == {(si,bi) for si,scan in enumerate(scans) for bi in range(len(scan['ranges']))}
        comparison = {'performed':True,'csv':str(results[0].relative_to(BASE)),
                      'rows':len(rows),'valid_rows':valid_count,'maximum_coordinate_difference_m':max_error,
                      'every_original_beam_present_once':True,'angles_and_frames_match_source':True,
                      'passed':max_error <= 1e-12}
    run = json.loads((BASE/'capture'/'run_metadata.json').read_text(encoding='utf-8'))
    report = {'audit':'Independent stdlib audit; conversion module not imported',
              'source_sha256':sha(RAW),'source_hash_matches_capture_log':sha(RAW)==run['raw_capture_sha256'],
              'world_sha256':sha(SDF),'world_hash_matches_source':sha(SDF)==capture['source']['world_sdf_sha256'],
              'scans':len(scans),'total_beams':sum(len(s['ranges']) for s in scans),
              'counts':dict(all_status),'all_counts_match_expected_720':all(len(s['ranges'])==720 for s in scans),
              'timestamps_strictly_increasing':all(d>0 for d in diffs),
              'timestamp_interval_min_s':min(diffs),'timestamp_interval_max_s':max(diffs),
              'static_ranges_identical_across_scans':all(s['ranges']==scans[0]['ranges'] for s in scans[1:]),
              'all_geometric_hit_classes_agree':all(not s['ideal_vs_measured_hit_mismatches'] for s in per_scan),
              'geometry_method':'Analytic ray/AABB intersections from collision box extents read directly from the SDF, at sensor height0.3m and identity orientation.',
              'geometry_limit':'Comparison against this ideal simulated scene; not a hardware accuracy certificate or an official tolerance. No noise configured.',
              'csv_comparison':comparison,'per_scan':per_scan}
    (BASE/'AUDITORIA_INDEPENDENTE.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k!='per_scan'},ensure_ascii=False,indent=2))
    print('First-scan geometry:',json.dumps(per_scan[0]['range_residual_abs_m']))
    print('First-scan ideal hits:',json.dumps(per_scan[0]['ideal_ray_box_hits']))


if __name__ == '__main__':
    main()
