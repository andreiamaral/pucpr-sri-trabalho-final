"""Convert captured ROS LaserScan messages to Cartesian points without changing raw data."""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

ENCODED_NONFINITE = {'NaN': math.nan, 'Infinity': math.inf, '-Infinity': -math.inf}


def real_number(value):
    if isinstance(value, bool):
        raise ValueError('Boolean is not a range measurement.')
    if isinstance(value, (float, int)):
        return float(value)
    if isinstance(value, str) and value in ENCODED_NONFINITE:
        return ENCODED_NONFINITE[value]
    raise ValueError(f'Unexpected range encoding: {value!r}')


def convert_one(scan):
    fields = ('angle_min', 'angle_max', 'angle_increment', 'range_min', 'range_max')
    if any(not math.isfinite(real_number(scan[k])) for k in fields):
        raise ValueError('Nonfinite angle/range metadata.')
    a0, step = float(scan['angle_min']), float(scan['angle_increment'])
    low, high = float(scan['range_min']), float(scan['range_max'])
    if step == 0 or not 0 <= low <= high or not scan['ranges']:
        raise ValueError('Invalid angle increment, range bounds, or empty scan.')
    if not isinstance(scan['header']['frame_id'], str) or not scan['header']['frame_id']:
        raise ValueError('Missing sensor frame.')
    rows = []
    for i, raw in enumerate(scan['ranges']):
        r = real_number(raw)
        angle = a0 + i * step
        if math.isnan(r):
            reason = 'nan'
        elif math.isinf(r):
            reason = 'positive_infinity' if r > 0 else 'negative_infinity'
        elif r < low:
            reason = 'below_range_min'
        elif r > high:
            reason = 'above_range_max'
        else:
            reason = 'valid'
        rows.append({'beam_index': i, 'angle_rad': angle, 'range_raw': raw,
                     'status': reason, 'x_m': r * math.cos(angle) if reason == 'valid' else None,
                     'y_m': r * math.sin(angle) if reason == 'valid' else None})
    return rows


def write_csv(path, rows, columns):
    with path.open('w', encoding='utf-8', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader(); writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    raw_bytes = args.input.read_bytes()
    capture = json.loads(raw_bytes)
    scans = capture['scans']
    if not scans:
        raise ValueError('Capture contains no LaserScan messages.')
    if args.output.exists() and any(args.output.iterdir()):
        raise ValueError('Output directory is not empty; choose a new run folder.')
    args.output.mkdir(parents=True, exist_ok=True)
    all_rows, per_scan, selected = [], [], None
    totals = Counter()
    max_range_error, max_angle_error = 0.0, 0.0
    for index, scan in enumerate(scans):
        rows = convert_one(scan)
        stamp = scan['header']['stamp']
        frame = scan['header']['frame_id']
        counts = Counter(row['status'] for row in rows)
        totals.update(counts)
        if selected is None and counts['valid']:
            selected = index
        endpoint = scan['angle_min'] + (len(rows)-1) * scan['angle_increment']
        discrepancy = abs(endpoint-scan['angle_max'])
        allowance = max(1e-5, abs(scan['angle_increment']) * 1e-3)
        per_scan.append({'scan_index':index, 'stamp':stamp, 'frame_id':frame,
                         'beams':len(rows),'counts':dict(counts),
                         'last_angle_calculated_rad':endpoint,
                         'angle_max_discrepancy_rad':discrepancy,
                         'angle_metadata_consistent':discrepancy<=allowance})
        for row in rows:
            all_rows.append({'scan_index':index,'stamp_sec':stamp['sec'],
                             'stamp_nanosec':stamp['nanosec'],'frame_id':frame,**row})
            if row['status'] == 'valid':
                r = float(row['range_raw'])
                max_range_error=max(max_range_error,abs(math.hypot(row['x_m'],row['y_m'])-r))
                if r > 0:
                    delta=math.atan2(row['y_m'],row['x_m'])-row['angle_rad']
                    max_angle_error=max(max_angle_error,abs(math.atan2(math.sin(delta),math.cos(delta))))
    if selected is None:
        raise ValueError('Capture has no finite in-range returns; no Cartesian plot generated.')
    selected_rows=[row for row in all_rows if row['scan_index']==selected]
    valid_rows=[row for row in selected_rows if row['status']=='valid']
    write_csv(args.output/'all_beams.csv',all_rows,list(all_rows[0]))
    write_csv(args.output/'selected_scan_all_beams.csv',selected_rows,list(selected_rows[0]))
    write_csv(args.output/'selected_scan_points.csv',valid_rows,list(valid_rows[0]))
    summary={'schema':'mestrado.lidar.cartesian.v1',
             'created_at_utc':datetime.now(timezone.utc).isoformat(),
             'source_capture':str(args.input.resolve()),
             'source_sha256':hashlib.sha256(raw_bytes).hexdigest(),
             'source':capture.get('source',{}),
             'conversion_source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
             'formula':'theta_i=angle_min+i*angle_increment; x_i=r_i*cos(theta_i); y_i=r_i*sin(theta_i)',
             'range_policy':'finite values with range_min <= r <= range_max; original beam indices preserved',
             'selection_rule':'first received scan containing at least one finite in-range return',
             'selected_scan_index':selected,'selected_scan':per_scan[selected],
             'selected_scan_metadata':{k:scans[selected][k] for k in ('angle_min','angle_max','angle_increment','range_min','range_max','time_increment','scan_time')},
             'scans':per_scan,'scans_count':len(scans),'total_beams':len(all_rows),'counts':dict(totals),
             'selected_bounds_m':{'x_min':min(x['x_m'] for x in valid_rows),
                                  'x_max':max(x['x_m'] for x in valid_rows),
                                  'y_min':min(x['y_m'] for x in valid_rows),
                                  'y_max':max(x['y_m'] for x in valid_rows)},
             'numerical_checks':{'max_inverse_range_error_m':max_range_error,
                                 'max_wrapped_inverse_angle_error_rad':max_angle_error,
                                 'inverse_consistency_passed':max_range_error<1e-10 and max_angle_error<1e-10,
                                 'all_angle_metadata_consistent':all(s['angle_metadata_consistent'] for s in per_scan)},
             'interpretation':'single-scan endpoint cloud in the reported sensor frame; no world/odom transform, scan fusion, free-space inference, occupancy grid, or SLAM'}
    (args.output/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'scans':len(scans),'selected_scan':selected,'selected_counts':per_scan[selected]['counts'],
                      'total_counts':dict(totals),'numerical_checks':summary['numerical_checks']}))


if __name__=='__main__':
    main()
