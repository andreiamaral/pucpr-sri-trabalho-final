#!/usr/bin/env python3
"""Retain diagnostics for every map point; no filtering or rewriting of measured data."""
import csv
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

def main():
    out = ROOT / 'resultados'
    selected = json.loads((out / 'selected_run.json').read_text())
    run = ROOT / selected['folder']
    origin = json.loads((out / 'odom_origin.json').read_text())
    geometry = json.loads((out / 'geometry.json').read_text())
    with (out / 'points_odom.csv').open() as handle:
        rows = list(csv.DictReader(handle))
    points = np.array([[float(r['x_truth']), float(r['y_truth'])] for r in rows])
    yaw = origin['truth_world_yaw']
    rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    points = points @ rotation.T + np.array(origin['truth_world_position'][:2])
    residual = np.full(len(rows), np.inf)
    nearest = np.full(len(rows), '', dtype=object)
    for obstacle in geometry['obstacles']:
        center = np.array(obstacle['center'][:2]); half = np.array(obstacle['size'][:2]) / 2
        xmin, ymin = center-half; xmax, ymax = center+half
        for a, b in [((xmin,ymin),(xmax,ymin)), ((xmax,ymin),(xmax,ymax)), ((xmax,ymax),(xmin,ymax)), ((xmin,ymax),(xmin,ymin))]:
            a,b=np.array(a),np.array(b); delta=b-a
            fraction=np.clip(((points-a)@delta)/(delta@delta),0,1)
            distances=np.linalg.norm(points-(a+fraction[:,None]*delta),axis=1)
            improved=distances<residual
            nearest[improved]=obstacle.get('name', obstacle.get('id','unknown'))
            residual=np.minimum(residual,distances)
    scans={r['scan_id']:r for r in (json.loads(line) for line in (run/'scans.jsonl').read_text().splitlines())}
    largest=[]
    for index in np.argsort(residual)[-20:][::-1]:
        row=rows[int(index)]; beam=int(row['beam_index']); scan=scans[row['scan_id']]
        largest.append({'point':row,'world_xy':points[index].tolist(),'surface_residual_m':float(residual[index]),'nearest_surface':nearest[index],
                        'neighboring_native_ranges':{str(i):scan['ranges'][i] for i in range(max(0,beam-3),min(len(scan['ranges']),beam+4))}})
    result={'method':'Euclidean distance to nearest XY edge of known static obstacle boxes. Full 3D observed base pose transforms LiDAR samples before planar alignment. No points removed.',
            'point_count':len(rows),'count_residual_gt_0p05m':int(np.sum(residual>.05)),'count_residual_gt_0p10m':int(np.sum(residual>.1)),
            'count_residual_gt_0p20m':int(np.sum(residual>.2)), 'largest_20_truth_surface_residuals':largest}
    (out/'outlier_diagnostics.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='largest_20_truth_surface_residuals'},indent=2))
    print(json.dumps(largest[:5],indent=2))

if __name__=='__main__':main()
