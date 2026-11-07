#!/usr/bin/env python3
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics

ROOT=Path(__file__).resolve().parents[1]
def loadlines(p):return [json.loads(x) for x in p.read_text().splitlines() if x]
def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def quantile(values,p):
    values=sorted(values);i=(len(values)-1)*p;lo=int(i);hi=min(len(values)-1,lo+1);return values[lo]+(values[hi]-values[lo])*(i-lo)
def dist_segment(x,y,x1,y1,x2,y2):
    dx,dy=x2-x1,y2-y1;t=max(0,min(1,((x-x1)*dx+(y-y1)*dy)/(dx*dx+dy*dy)));return math.hypot(x-(x1+t*dx),y-(y1+t*dy))
def surface_distance(x,y,obstacles):
    best=float('inf')
    for o in obstacles:
        cx,cy=o['center'][:2];sx,sy=o['size'][:2];x0,x1=cx-sx/2,cx+sx/2;y0,y1=cy-sy/2,cy+sy/2
        best=min(best,dist_segment(x,y,x0,y0,x1,y0),dist_segment(x,y,x1,y0,x1,y1),dist_segment(x,y,x1,y1,x0,y1),dist_segment(x,y,x0,y1,x0,y0))
    return best
def clearance(r,o):
    cx,cy=o['center'][:2];sx,sy=o['size'][:2]
    return math.hypot(max(abs(r['x']-cx)-sx/2,0),max(abs(r['y']-cy)-sy/2,0))-.12

def main():
    selected=json.loads((ROOT/'resultados/selected_run.json').read_text());attempt=ROOT/selected['folder'];out=ROOT/'resultados'
    enc=loadlines(attempt/'encoders_native.jsonl');truth=loadlines(attempt/'truth_native.jsonl');truth_by={r['stamp_ns']:r for r in truth};origin=json.loads((attempt/'odom_origin.json').read_text());geom=json.loads((attempt/'geometry.json').read_text());mapping=json.loads((attempt/'mapping_summary.json').read_text());events=json.loads((attempt/'controller/events.json').read_text());commands=loadlines(attempt/'controller/commands.jsonl');acq=loadlines(attempt/'sensor_acquisitions.jsonl');scans=loadlines(attempt/'scans.jsonl');transforms=loadlines(attempt/'scan_transforms.jsonl')
    x0,y0=origin['truth_world_position'][:2];a0=origin['truth_world_yaw'];c,s=math.cos(a0),math.sin(a0)
    trajectory=[]
    for e in enc:
        t=truth_by[e['stamp_ns']];dx,dy=t['x']-x0,t['y']-y0;tx,ty=c*dx+s*dy,-s*dx+c*dy;tyaw=wrap(t['yaw']-a0)
        trajectory.append({'t_sim':e['t_sim'],'stamp_ns':e['stamp_ns'],'odom_x':e['odom_x'],'odom_y':e['odom_y'],'odom_yaw':e['odom_yaw'],'truth_x':tx,'truth_y':ty,'truth_yaw':tyaw,'position_error_m':math.hypot(e['odom_x']-tx,e['odom_y']-ty),'yaw_error_rad':wrap(e['odom_yaw']-tyaw),'actual_v':t['actual_v'],'actual_w':t['actual_w'],'contact_obstacle_count':t['contact_obstacle_count']})
    with (out/'trajectory.csv').open('w',newline='') as h:w=csv.DictWriter(h,fieldnames=list(trajectory[0]));w.writeheader();w.writerows(trajectory)
    residuals={'odom':[],'truth':[],'untransformed_local':[]};scan_ids=set();beam_keys=set();duplicated_points=0;point_count=0
    with (out/'points_odom.csv').open() as h:
        for row in csv.DictReader(h):
            point_count+=1;scan_ids.add(row['scan_id']);key=(row['scan_id'],int(row['beam_index']))
            if key in beam_keys:duplicated_points+=1
            beam_keys.add(key)
            for mode,xname,yname in [('odom','x_odom','y_odom'),('truth','x_truth','y_truth'),('untransformed_local','x_lidar','y_lidar')]:
                x,y=float(row[xname]),float(row[yname]);wx,wy=x0+c*x-s*y,y0+s*x+c*y;residuals[mode].append(surface_distance(wx,wy,geom['obstacles']))
    residual_stats={mode:{'median_m':statistics.median(values),'mean_m':statistics.mean(values),'rmse_m':math.sqrt(statistics.mean(v*v for v in values)),'p95_m':quantile(values,.95),'max_m':max(values)} for mode,values in residuals.items()}
    path=lambda keyx,keyy:sum(math.hypot(b[keyx]-a[keyx],b[keyy]-a[keyy]) for a,b in zip(trajectory,trajectory[1:]))
    yaw_travel=sum(abs(wrap(b['truth_yaw']-a['truth_yaw'])) for a,b in zip(trajectory,trajectory[1:]))
    metrics={'native_acquisitions':len(acq),'scans_received':len(scans),'scans_processed':mapping['scans_processed'],'points_accumulated':point_count,'discarded_beams':mapping['discarded_beams'],'duplicates_in_point_csv':duplicated_points,'distinct_scan_ids_in_points':len(scan_ids),'unique_cells_0p10m':mapping['unique_cells_0p10m'],
             'odom_path_length_m':path('odom_x','odom_y'),'truth_path_length_m':path('truth_x','truth_y'),'truth_net_displacement_m':math.hypot(trajectory[-1]['truth_x'],trajectory[-1]['truth_y']),
             'truth_yaw_travel_rad':yaw_travel,'truth_yaw_span_rad':max(r['truth_yaw'] for r in trajectory)-min(r['truth_yaw'] for r in trajectory),
             'position_drift_final_m':trajectory[-1]['position_error_m'],'position_drift_max_m':max(r['position_error_m'] for r in trajectory),'yaw_drift_final_rad':trajectory[-1]['yaw_error_rad'],'yaw_drift_max_abs_rad':max(abs(r['yaw_error_rad']) for r in trajectory),
             'min_conservative_clearance_m':min(clearance(r,o) for r in truth for o in geom['obstacles']),'max_contact_obstacle_count':max(r['contact_obstacle_count'] for r in truth),'max_tilt_deg':max(math.degrees(math.acos(max(-1,min(1,r['orientation_matrix'][8])))) for r in truth),
             'final_actual_v_m_s':truth[-1]['actual_v'],'final_actual_w_rad_s':truth[-1]['actual_w'],'final_pose_odom_xyyaw':[trajectory[-1]['odom_x'],trajectory[-1]['odom_y'],trajectory[-1]['odom_yaw']],'final_pose_truth_odom_xyyaw':[trajectory[-1]['truth_x'],trajectory[-1]['truth_y'],trajectory[-1]['truth_yaw']],
             'surface_residuals':residual_stats,'turn_events':[e for e in events if e.get('to','').startswith('TURN_')]}
    checks=[]
    def check(name,value):checks.append({'name':name,'passed':bool(value)})
    check('native_acquisition_count_equals_received_scans',len(acq)==len(scans))
    check('every_acquisition_has_correct_schedule',all(a['stamp_ns']==a['scheduled_acquisition_ns'] for a in acq))
    check('acquisition_period_100ms',all(b['stamp_ns']-a['stamp_ns']==100000000 for a,b in zip(acq,acq[1:])))
    check('all_scans_have_360_ranges',all(len(scan['ranges'])==360 for scan in scans))
    check('instantaneous_scan_contract',all(scan['time_increment']==0 for scan in scans))
    check('all_received_scans_mapped',mapping['all_scans_transformed'] and len(transforms)==len(scans))
    check('no_duplicate_scans_or_points',mapping['duplicate_messages']==0 and duplicated_points==0)
    check('map_count_matches_csv',point_count==mapping['points_accumulated'])
    check('finite_and_discarded_account_for_all_beams',point_count+sum(mapping['discarded_beams'].values())==sum(len(scan['ranges']) for scan in scans))
    check('tf_requested_at_scan_timestamp',all(t['query_stamp_ns']==t['transform']['header']['stamp']['sec']*1000000000+t['transform']['header']['stamp']['nanosec'] for t in transforms))
    check('actual_motion_translation',metrics['truth_path_length_m']>2 and metrics['truth_net_displacement_m']>1)
    check('actual_motion_rotation',metrics['truth_yaw_travel_rad']>.5 and metrics['truth_yaw_span_rad']>.5)
    check('observed_final_physical_stop',abs(metrics['final_actual_v_m_s'])<.01 and abs(metrics['final_actual_w_rad_s'])<.02 and commands[-1]['v']==0 and commands[-1]['w']==0)
    check('no_elevated_contact_observed',metrics['max_contact_obstacle_count']==0)
    check('conservative_clearance_positive',metrics['min_conservative_clearance_m']>0)
    check('odom_map_surface_residual_better_than_raw_local',residual_stats['odom']['rmse_m']<residual_stats['untransformed_local']['rmse_m'])
    summary={'exercise':'A04-2 / SRI4-TF p35','selected_run':selected,'all_passed':all(row['passed'] for row in checks),'checks':checks,'metrics':metrics,'mapping':mapping,'odometry':'Wheel encoder integration; no ground-truth corrections','origin':origin,'limits':['Ideal static simulator with noise=0; no hardware validation.','Planar wheel odometry drifts; fixed 1.112 multiplier comes from installed official YAML, not fitted to this experiment.','LiDAR acquisition is instantaneous fixed-image sampling, time_increment=0; no physical rolling-scan deskew.','Ground truth used only for evaluation and pairing diagnostics, not estimated transforms.','Points are accumulated surfaces, not an occupancy grid, SLAM map or localization solution.']}
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n');(out/'origin.json').write_text(json.dumps(origin,indent=2)+'\n')
    (out/'surface_residuals.json').write_text(json.dumps(residual_stats,indent=2)+'\n')
    print(json.dumps({'all_passed':summary['all_passed'],'checks':len(checks),'metrics':metrics},indent=2))

if __name__=='__main__':main()
