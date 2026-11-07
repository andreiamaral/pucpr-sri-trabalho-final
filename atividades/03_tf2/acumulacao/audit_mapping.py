#!/usr/bin/env python3
"""Independent audit: read captures, recalculate encoders/TF/all points, write JSON.
Uses stdlib only; never imports executor code, executes ROS or runs a simulator.
"""
from pathlib import Path
from collections import Counter, defaultdict
import csv
import hashlib
import heapq
import json
import math
import re
import struct

ROOT=Path(__file__).resolve().parent
OFFSET=[-.03,0.,.173]
RADIUS=.033
SEPARATION=.16*1.112
TOL=1e-9

def loads(s):
    def bad(value): raise ValueError('Nonstandard JSON constant: '+value)
    return json.loads(s,parse_constant=bad)
def read(p):return loads(p.read_text(encoding='utf-8-sig'))
def lines(p):return [loads(s) for s in p.read_text(encoding='utf-8-sig').splitlines() if s]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def ns(s):return s['sec']*10**9+s['nanosec']
def xyz(v):return [v['x'],v['y'],v['z']]
def quat(q):return [q['x'],q['y'],q['z'],q['w']]
def f32(v):return struct.unpack('f',struct.pack('f',v))[0]
def wrapped(a):return math.atan2(math.sin(a),math.cos(a))
def rotate_matrix(q):
    x,y,z,w=q
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
def mv(a,p):return [sum(a[i][j]*p[j] for j in range(3)) for i in range(3)]
def apply(t,p):
    a=t['transform'];r=mv(rotate_matrix(quat(a['rotation'])),p)
    return [v+d for v,d in zip(r,xyz(a['translation']))]
def stats(values):
    a=sorted(values)
    def percentile(p):
        k=(len(a)-1)*p;lo=int(k);hi=min(lo+1,len(a)-1)
        return a[lo]+(a[hi]-a[lo])*(k-lo)
    return {'count':len(a),'mean':sum(a)/len(a),'median':percentile(.5),'p95':percentile(.95),'max':a[-1],'min':a[0]} if a else None
def valid_distance(value,scan):
    if isinstance(value,str):return False,{'Infinity':'positive_infinity','-Infinity':'negative_infinity','NaN':'nan'}[value]
    if not math.isfinite(value):raise ValueError('Nonfinite unencoded range')
    if value<scan['range_min']:return False,'below_range_min'
    if value>scan['range_max']:return False,'above_range_max'
    return True,None
def boundary_distance_xy(p,box):
    lo,hi=box
    d=[max(lo[i]-p[i],0.,p[i]-hi[i]) for i in range(2)]
    if max(d)>0:return math.hypot(*d)
    return min(p[0]-lo[0],hi[0]-p[0],p[1]-lo[1],hi[1]-p[1])
def signed_distance_xy(p,box):
    lo,hi=box
    outside=any(p[i]<lo[i] or p[i]>hi[i] for i in range(2))
    d=boundary_distance_xy(p,box)
    return d if outside else -d
def ray_box(origin,direction,box):
    lo,hi=box;tmin=-math.inf;tmax=math.inf
    for i in range(3):
        if abs(direction[i])<1e-14:
            if not lo[i]<=origin[i]<=hi[i]:return None
        else:
            a=(lo[i]-origin[i])/direction[i];b=(hi[i]-origin[i])/direction[i]
            tmin=max(tmin,min(a,b));tmax=min(tmax,max(a,b))
    if tmax<max(tmin,0.):return None
    return tmin if tmin>=0 else tmax

def main():
    selection=read(ROOT/'resultados/selected_run.json');folder=ROOT/selection['folder'];folder.resolve().relative_to(ROOT)
    checks=[]
    def check(name,passed,detail=None):
        row={'name':name,'passed':bool(passed)}
        if detail is not None:row['detail']=detail
        checks.append(row)
    source_names=['execution.json','geometry.json','sensor_config.json','odom_origin.json','mapping_summary.json',
                  'encoders_native.jsonl','encoders_ros.jsonl','truth_native.jsonl','truth_ros.jsonl',
                  'sensor_acquisitions.jsonl','scans.jsonl','odom.jsonl','tf.jsonl','tf_static.jsonl','clock.jsonl',
                  'scan_transforms.jsonl','scan_filtering.jsonl','coverage.csv','points_odom.csv','scenario.wbt',
                  'controller/commands.jsonl','controller/events.json','controller/controller_summary.json','robot.urdf']
    execution=read(folder/'execution.json');geometry=read(folder/'geometry.json');config=read(folder/'sensor_config.json')
    origin=read(folder/'odom_origin.json');summary=read(folder/'mapping_summary.json')
    enc=lines(folder/'encoders_native.jsonl');enc_ros=lines(folder/'encoders_ros.jsonl')
    truth=lines(folder/'truth_native.jsonl');truth_ros=lines(folder/'truth_ros.jsonl')
    acquisition=lines(folder/'sensor_acquisitions.jsonl');scans=lines(folder/'scans.jsonl')
    odom=lines(folder/'odom.jsonl');tf=[t for b in lines(folder/'tf.jsonl') for t in b['transforms']]
    static=[t for b in lines(folder/'tf_static.jsonl') for t in b['transforms']]
    clock=[ns(v['clock']) for v in lines(folder/'clock.jsonl')]
    scan_tf=lines(folder/'scan_transforms.jsonl');filters=lines(folder/'scan_filtering.jsonl')
    cover=list(csv.DictReader((folder/'coverage.csv').open(encoding='utf8',newline='')))
    commands=lines(folder/'controller/commands.jsonl');controller=read(folder/'controller/controller_summary.json')
    ei={v['stamp_ns']:v for v in enc};ti={v['stamp_ns']:v for v in truth}
    oi={ns(v['header']['stamp']):v for v in odom};tfi={ns(v['header']['stamp']):v for v in tf}
    si={s['scan_id']:s for s in scans if 'scan_id' in s};fi={v['scan_id']:v for v in filters}
    sti={v['scan_id']:v for v in scan_tf};clock_set=set(clock)
    check('successful_selected_execution', execution['result_code']==0 and execution['mapper_exit_code']==0 and execution['controller_exit_code']==0)
    check('executed_world_hash',sha(folder/'scenario.wbt')==execution['world_sha256'])
    check('executed_snapshot_hashes',all(sha(folder/'scripts'/name)==h for name,h in execution['snapshot_hashes'].items()))
    asset_manifest=read(ROOT/'assets/manifest.json');asset_source=read(ROOT/'assets/odometry_parameter_source.json')
    check('asset_hashes',all(sha(ROOT/a['path'])==a['local_sha256'] for a in asset_manifest))
    check('installed_calibration_hash',sha(ROOT/'assets/ros2control_source.yml')==asset_source['sha256'])
    yaml=(ROOT/'assets/ros2control_source.yml').read_text()
    values={k:float(re.search(r'^\s*'+k+r':\s*([\d.]+)',yaml,re.M).group(1)) for k in ['wheel_radius','wheel_separation','wheel_separation_multiplier']}
    check('calibration_matches_official_preserved_source',values=={'wheel_radius':RADIUS,'wheel_separation':.16,'wheel_separation_multiplier':1.112}
          and config['wheel_separation_effective_m']==SEPARATION)
    copy_names=['mapping_summary.json','sensor_config.json','odom_origin.json','geometry.json','points_odom.csv','coverage.csv']
    check('published_result_copies_exact',all(sha(folder/n)==sha(ROOT/'resultados'/n) for n in copy_names))

    world=(folder/'scenario.wbt').read_text();box_list=[];world_ok=True
    for o in geometry['obstacles']:
        matches=[line for line in world.splitlines() if 'name "'+o['name']+'"' in line]
        if len(matches)!=1:world_ok=False;continue
        line=matches[0]
        center=[float(x) for x in re.search(r'translation ([\d.\- ]+) name',line).group(1).split()]
        sizes=[[float(x) for x in m.split()] for m in re.findall(r'Box \{ size ([\d.\- ]+)',line)]
        world_ok &= center==o['center'] and sizes==[o['size'],o['size']] and 'rotation' not in line
        box_list.append(([c-s/2 for c,s in zip(center,o['size'])],[c+s/2 for c,s in zip(center,o['size'])]))
    check('geometry_matches_executed_six_world_boxes',world_ok and len(box_list)==6)
    check('noise_zero_in_world', 'RobotisLds01 { noise 0 }' in world and config['noise']==0 and geometry['noise']==0)
    check('native_sensor_sampling_configuration',config['sampling_period_ms']==100 and config['basic_time_step_ms']==20
          and config['horizontal_resolution']==360 and config['number_of_layers']==1 and config['base_to_lidar_xyz']==OFFSET)
    check('origin_is_first_encoder_pair',origin['stamp_ns']==enc[0]['stamp_ns'] and origin['initial_encoder_left_rad']==enc[0]['left_rad']
          and origin['initial_encoder_right_rad']==enc[0]['right_rad'] and origin['truth_world_position']==truth[0]['position']
          and origin['truth_world_orientation_matrix']==truth[0]['orientation_matrix'])
    check('native_encoder_and_truth_unique_synchronized',len(ei)==len(enc)==len(ti)==len(truth) and set(ei)==set(ti))
    check('native_time_regular_20ms',all(b['stamp_ns']-a['stamp_ns']==20_000_000 for a,b in zip(enc,enc[1:])))
    check('ros_encoder_subset_equals_native',all(v==ei[v['stamp_ns']] for v in enc_ros))
    check('ros_truth_subset_equals_native',all(v==ti[v['stamp_ns']] for v in truth_ros))

    x=y=yaw=0.;expected_encoder={};integration_errors=[];delta_errors=[]
    previous=None
    for row in enc:
        stamp=row['stamp_ns']
        if previous is None:dl=dr=ds=angle=dt=0.
        else:
            dt=(stamp-previous['stamp_ns'])*1e-9
            dl=(row['left_rad']-previous['left_rad'])*RADIUS;dr=(row['right_rad']-previous['right_rad'])*RADIUS
            ds=(dl+dr)/2;angle=(dr-dl)/SEPARATION;half=angle/2
            # Alternative exact-arc identity: midpoint direction times sinc(half).
            sinc=math.sin(half)/half if abs(half)>1e-8 else 1-half*half/6+half**4/120
            travel=ds*sinc;x+=travel*math.cos(yaw+half);y+=travel*math.sin(yaw+half);yaw+=angle
        expected_encoder[stamp]=(x,y,yaw,ds/dt if dt else 0.,angle/dt if dt else 0.)
        integration_errors.append(max(abs(x-row['odom_x']),abs(y-row['odom_y']),abs(yaw-row['odom_yaw'])))
        delta_errors.append(max(abs(row[k]-v) for k,v in [('dt_s',dt),('dl_m',dl),('dr_m',dr),('ds_m',ds),('dtheta_rad',angle)]))
        previous=row
    check('encoder_arc_independent_recalculation',max(integration_errors)<=TOL,max(integration_errors))
    check('all_recorded_encoder_deltas_correct',max(delta_errors)<=TOL,max(delta_errors))
    odom_errors=[];tf_errors=[];quat_norm_errors=[]
    for stamp,row in oi.items():
        ex,ey,a,v,w=expected_encoder[stamp];q=row['pose']['pose']['orientation'];p=row['pose']['pose']['position']
        odom_errors.append(max(abs(p['x']-ex),abs(p['y']-ey),abs(p['z']),abs(q['z']-math.sin(a/2)),abs(q['w']-math.cos(a/2)),abs(q['x']),abs(q['y']),
                               abs(row['twist']['twist']['linear']['x']-v),abs(row['twist']['twist']['angular']['z']-w)))
        quat_norm_errors.append(abs(sum(c*c for c in quat(q))-1))
    check('odometry_values_and_velocities_match_encoder_integration',max(odom_errors)<=TOL)
    check('odometry_frames_and_unknown_covariance_documented',all(v['header']['frame_id']=='odom' and v['child_frame_id']=='base_link' for v in odom)
          and 'not estimated' in config['odometry_covariance'])
    for stamp,t in tfi.items():
        ex,ey,a,_,_=expected_encoder[stamp];got=t['transform'];q=got['rotation'];p=got['translation']
        tf_errors.append(max(abs(p['x']-ex),abs(p['y']-ey),abs(p['z']),abs(q['z']-math.sin(a/2)),abs(q['w']-math.cos(a/2)),abs(q['x']),abs(q['y'])))
    check('dynamic_tf_matches_encoders_without_truth',max(tf_errors)<=TOL and all(t['header']['frame_id']=='odom' and t['child_frame_id']=='base_link' for t in tf))
    check('static_tf_exact_extrinsic',len(static)==1 and static[0]['header']['frame_id']=='base_link' and static[0]['child_frame_id']=='lidar_link'
          and xyz(static[0]['transform']['translation'])==OFFSET and quat(static[0]['transform']['rotation'])==[0.,0.,0.,1.])
    check('quaternion_unit_norm',max(quat_norm_errors)<=TOL)
    check('clock_monotone_20ms',all(b-a==20_000_000 for a,b in zip(clock,clock[1:])))

    aq={a['stamp_ns']:a for a in acquisition if 'stamp_ns' in a};period=100_000_000;enable=config['enable_sim_ns']
    check('one_native_acquisition_each_100ms',len(aq)==len(acquisition) and all(a['acquisition_index']==i
          and a['stamp_ns']==a['scheduled_acquisition_ns']==enable+(i+1)*period
          and a['native_range_count']==360 and a['lidar_sampling_period_ms']==100 for i,a in enumerate(acquisition)))
    keys=[tuple(s['acquisition_key']) for s in scans]
    scan_stamps={ns(s['header']['stamp']) for s in scans}
    check('every_acquisition_received_once',len(keys)==len(set(keys))==len(si)==len(acquisition) and scan_stamps==set(aq))
    check('all_scan_times_have_native_ros_tf_clock_truth',all(s in ei and s in ti and s in oi and s in tfi and s in clock_set for s in scan_stamps))
    fov=config['field_of_view_rad'];n=config['horizontal_resolution']
    angles={'angle_min':f32(fov/2-fov/(2*n)),'angle_max':f32(-fov/2+fov/(2*n)),'angle_increment':f32(-fov/n)}
    check('scan_angles_are_native_pixel_centers',all(all(s[k]==v for k,v in angles.items()) for s in scans))
    check('scan_snapshot_metadata',all(s['header']['frame_id']=='lidar_link' and len(s['ranges'])==360
          and s['time_increment']==0 and s['scan_time']==f32(.1) and s['range_min']==f32(.12) and s['range_max']==3.5 for s in scans))
    check('one_transform_and_filter_record_per_scan',len(sti)==len(scan_tf)==len(fi)==len(filters)==len(si) and set(sti)==set(fi)==set(si))
    composed_errors=[];timestamp_ok=True
    for sid,s in si.items():
        stamp=ns(s['header']['stamp']);record=sti[sid];t=record['transform'];a=expected_encoder[stamp][2];ex,ey=expected_encoder[stamp][:2]
        expected_t=[ex+math.cos(a)*OFFSET[0],ey+math.sin(a)*OFFSET[0],OFFSET[2]]
        composed_errors.append(max(abs(c-d) for c,d in zip(xyz(t['transform']['translation']),expected_t)))
        composed_errors.append(max(abs(c-d) for c,d in zip(quat(t['transform']['rotation']),[0.,0.,math.sin(a/2),math.cos(a/2)])))
        timestamp_ok &= record['query_stamp_ns']==ns(t['header']['stamp'])==stamp and t['header']['frame_id']=='odom' and t['child_frame_id']=='lidar_link'
    check('scan_tf_exact_timestamp_and_frames',timestamp_ok)
    check('scan_tf_composition_matches_encoder_extrinsic',max(composed_errors)<=TOL,max(composed_errors))

    valid_keys=set();reject_totals=Counter();filter_ok=True
    for sid,s in si.items():
        rejected=[]
        for i,r in enumerate(s['ranges']):
            ok,reason=valid_distance(r,s)
            if ok:valid_keys.add((sid,i))
            else:rejected.append({'beam_index':i,'reason':reason});reject_totals[reason]+=1
        expected_valid=len(s['ranges'])-len(rejected)
        filter_ok &= fi[sid]['rejected']==rejected and fi[sid]['valid_points']==expected_valid and fi[sid]['ranges_total']==len(s['ranges'])
    check('filter_reasons_inclusive_bounds_and_original_indices',filter_ok)
    check('ray_accounting_closes',len(valid_keys)+sum(reject_totals.values())==sum(len(s['ranges']) for s in scans)
          and len(valid_keys)==summary['points_accumulated'] and dict(reject_totals)==summary['discarded_beams'])

    ox,oy=origin['truth_world_position'][:2];oa=origin['truth_world_yaw'];co,so=math.cos(oa),math.sin(oa)
    def to_world(p):return [ox+co*p[0]-so*p[1],oy+so*p[0]+co*p[1],p[2]]
    def to_odom(p):
        dx,dy=p[0]-ox,p[1]-oy
        return [co*dx+so*dy,-so*dx+co*dy,p[2]]
    def surface(p):return min(boundary_distance_xy(p,b) for b in box_list)
    point_keys=set();cells=set();point_errors=[];truth_errors=[];angle_errors=[];point_count=0
    residuals={'odom':[],'truth':[],'sensor_anchored_initial':[]};per_scan=defaultdict(lambda:{'odom':[],'truth':[],'sensor_anchored_initial':[]})
    range_residuals=[];predicted_missing=0;point_duplicate=False;rows_per_scan=Counter();z_truth=[]
    surface_outliers=[];range_outliers=[]
    for row in csv.DictReader((folder/'points_odom.csv').open(encoding='utf8',newline='')):
        sid=row['scan_id'];i=int(row['beam_index']);key=(sid,i);s=si[sid];stamp=ns(s['header']['stamp'])
        point_duplicate |= key in point_keys;point_keys.add(key);rows_per_scan[sid]+=1;point_count+=1
        r=s['ranges'][i];theta=s['angle_min']+i*s['angle_increment'];local=[r*math.cos(theta),r*math.sin(theta),0.]
        angle_errors.append(max(abs(float(row['angle_rad'])-theta),abs(float(row['range_m'])-r),abs(float(row['t_sim'])-stamp*1e-9)))
        projected=apply(sti[sid]['transform'],local)
        actual_local=[float(row[k]) for k in ['x_lidar','y_lidar','z_lidar']];actual_odom=[float(row[k]) for k in ['x_odom','y_odom','z_odom']]
        point_errors.append(max(math.dist(local,actual_local),math.dist(projected,actual_odom)))
        cells.add((math.floor(projected[0]/.1),math.floor(projected[1]/.1)))
        tr=ti[stamp];rot=[tr['orientation_matrix'][j:j+3] for j in (0,3,6)]
        base_point=[a+b for a,b in zip(local,OFFSET)];rotated=mv(rot,base_point)
        truth_world=[a+b for a,b in zip(tr['position'],rotated)];truth_point=to_odom(truth_world)
        actual_truth=[float(row[k]) for k in ['x_truth','y_truth','z_truth']]
        truth_errors.append(math.dist(truth_point,actual_truth));z_truth.append(truth_world[2])
        worlds={'odom':to_world(projected),'truth':truth_world,'sensor_anchored_initial':to_world(base_point)}
        row_distances={}
        for kind,p in worlds.items():
            d=surface(p);residuals[kind].append(d);per_scan[sid][kind].append(d)
            row_distances[kind]=d
        ray_origin=[a+b for a,b in zip(tr['position'],mv(rot,OFFSET))]
        direction=mv(rot,[math.cos(theta),math.sin(theta),0.])
        hit_pairs=[(hit,geometry['obstacles'][j]['name']) for j,box in enumerate(box_list) if (hit:=ray_box(ray_origin,direction,box)) is not None]
        hits=[p[0] for p in hit_pairs]
        if hits:range_residuals.append(abs(r-min(hits)))
        else:predicted_missing+=1
        detail={'scan_id':sid,'beam_index':i,'stamp_ns':stamp,'theta_rad':theta,'range_m':r,
                'neighbor_ranges':s['ranges'][max(0,i-2):min(len(s['ranges']),i+3)],'neighbor_start_index':max(0,i-2),
                'truth_world_point':truth_world,'odom_world_point':worlds['odom'],'truth_sensor_origin_world':ray_origin,
                'truth_ray_direction_world':direction,'surface_residual_m':row_distances,
                'nearest_surface':min((boundary_distance_xy(truth_world,b),geometry['obstacles'][j]['name']) for j,b in enumerate(box_list)),
                'first_analytic_ray_hit':min(hit_pairs) if hit_pairs else None,
                'range_residual_m':abs(r-min(hits)) if hits else None}
        heapq.heappush(surface_outliers,(row_distances['truth'],point_count,detail))
        if len(surface_outliers)>12:heapq.heappop(surface_outliers)
        if hits:
            heapq.heappush(range_outliers,(abs(r-min(hits)),point_count,detail))
            if len(range_outliers)>12:heapq.heappop(range_outliers)
    check('point_csv_exactly_one_row_for_each_valid_ray',not point_duplicate and point_keys==valid_keys and point_count==len(valid_keys))
    check('all_local_and_odom_coordinates_recalculated',max(point_errors)<=TOL,max(point_errors))
    check('all_angles_ranges_times_preserved',max(angle_errors)<=TOL,max(angle_errors))
    check('truth3d_projection_separate_and_correct',max(truth_errors)<=TOL,max(truth_errors))
    check('every_scan_valid_count_matches_point_csv',all(rows_per_scan[sid]==v['valid_points'] for sid,v in fi.items()))
    check('grid_cell_count_recomputed',len(cells)==summary['unique_cells_0p10m'])
    cumulative=0;coverage_ok=len(cover)==len(si);seen_cells=set()
    # Coverage derives from CSV order, without generating synthetic observations.
    points_by_scan=defaultdict(list)
    for row in csv.DictReader((folder/'points_odom.csv').open(encoding='utf8',newline='')):
        points_by_scan[row['scan_id']].append((math.floor(float(row['x_odom'])/.1),math.floor(float(row['y_odom'])/.1)))
    for row in cover:
        sid=row['scan_id'];before=len(seen_cells);seen_cells.update(points_by_scan[sid]);cumulative+=len(points_by_scan[sid])
        coverage_ok &= int(row['valid_points'])==len(points_by_scan[sid]) and int(row['cumulative_points'])==cumulative
        coverage_ok &= int(row['new_cells_0p10m'])==len(seen_cells)-before and int(row['cumulative_cells_0p10m'])==len(seen_cells)
    check('coverage_cumulative_accounting_recomputed',coverage_ok)
    check('no_unreported_scan_failures_or_duplicates',not summary['scan_failures'] and summary['duplicate_messages']==0
          and summary['scans_processed']==summary['unique_scans_received']==len(si) and summary['all_scans_transformed'])

    position_error=[];yaw_error=[];tilts=[];clearance=[];contact_hits=0;total_contacts=0;trajectory=[];step_distances=[]
    for row in truth:
        stamp=row['stamp_ns'];aligned=to_odom(row['position']);ex,ey,a,_,_=expected_encoder[stamp]
        position_error.append(math.hypot(ex-aligned[0],ey-aligned[1]));yaw_error.append(abs(wrapped(a-(row['yaw']-oa))))
        tilts.append(math.acos(max(-1,min(1,row['orientation_matrix'][8]))))
        clearance.append(min(signed_distance_xy(row['position'],b) for b in box_list)-.12)
        total_contacts+=len(row['contacts'])
        for contact in row['contacts']:
            p=contact['point']
            contact_hits+=any(all(lo[j]-1e-3<=p[j]<=hi[j]+1e-3 for j in range(3)) for lo,hi in box_list)
        trajectory.append(aligned[:2])
    step_distances=[math.dist(a,b) for a,b in zip(trajectory,trajectory[1:])]
    path=sum(step_distances);net=math.dist(trajectory[0],trajectory[-1]);yaw_span=max(r['yaw'] for r in truth)-min(r['yaw'] for r in truth)
    check('observed_motion_includes_translation_and_turn',path>1 and net>.5 and yaw_span>.5)
    check('no_observed_pose_teleport',max(step_distances)<.02,max(step_distances))
    check('no_recorded_obstacle_contacts',contact_hits==0 and total_contacts>0,{'obstacle_points':contact_hits,'total_points':total_contacts})
    end_stamp=truth[-1]['stamp_ns'];last=[r for r in truth if r['stamp_ns']>=end_stamp-500_000_000]
    stop_v=max(math.hypot(r['velocity_world'][0],r['velocity_world'][1]) for r in last);stop_w=max(abs(r['velocity_world'][5]) for r in last)
    check('final_stop_observed',stop_v<.005 and stop_w<.005 and all(r['applied_v']==r['applied_w']==0 for r in last)
          and controller['last_state']=='FINISHED' and controller['last_command']==[0.,0.])
    residual_stats={k:stats(v) for k,v in residuals.items()}
    check('odom_reduces_surface_residual_vs_fixed_sensor',residual_stats['odom']['median']<residual_stats['sensor_anchored_initial']['median']
          and residual_stats['odom']['p95']<residual_stats['sensor_anchored_initial']['p95'])
    scan_checkpoints=[]
    ordered=sorted(si,key=lambda sid:ns(si[sid]['header']['stamp']))
    candidates=[('initial',ordered[0]),
                ('translated',next(sid for sid in ordered if math.hypot(*expected_encoder[ns(si[sid]['header']['stamp'])][:2])>.75)),
                ('after_turn',next(sid for sid in ordered if abs(expected_encoder[ns(si[sid]['header']['stamp'])][2])>.7)),
                ('final',ordered[-1])]
    for label,sid in candidates:
        stamp=ns(si[sid]['header']['stamp'])
        scan_checkpoints.append({'label':label,'scan_id':sid,'stamp_ns':stamp,'odom_pose_xy_yaw':expected_encoder[stamp][:3],
                                 'valid_points':rows_per_scan[sid],'surface_residual_m':{k:stats(v) for k,v in per_scan[sid].items()}})
    hashes={str((folder/n).relative_to(ROOT)).replace('\\','/'):sha(folder/n) for n in source_names}
    for p in sorted((folder/'scripts').glob('*.py')):hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    for p in sorted((ROOT/'fontes').iterdir()):hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    for a in asset_manifest:hashes[a['path']]=sha(ROOT/a['path'])
    for n in ['assets/manifest.json','assets/odometry_parameter_source.json','assets/ros2control_source.yml','resultados/selected_run.json']:
        hashes[n]=sha(ROOT/n)
    report={'selected_run':selection,'all_passed':all(c['passed'] for c in checks),'check_count':len(checks),'failed_count':sum(not c['passed'] for c in checks),'checks':checks,
            'counts':{'native_encoder_rows':len(enc),'native_truth_rows':len(truth),'ros_encoder_rows':len(enc_ros),'ros_truth_rows':len(truth_ros),
                      'odom_rows':len(odom),'dynamic_tf':len(tf),'static_tf':len(static),'clock_rows':len(clock),'acquisitions':len(acquisition),'scans':len(scans),
                      'scan_transforms':len(scan_tf),'raw_rays':sum(len(s['ranges']) for s in scans),'valid_points':point_count,'rejected_rays':dict(reject_totals),'cells_0p10m':len(cells)},
            'metrics':{'max_encoder_arc_error':max(integration_errors),'max_encoder_delta_error':max(delta_errors),'max_odom_message_error':max(odom_errors),
                       'max_dynamic_tf_error':max(tf_errors),'max_scan_tf_composition_error':max(composed_errors),'max_point_conversion_error_m':max(point_errors),
                       'max_truth_point_conversion_error_m':max(truth_errors),'surface_residual_m':residual_stats,'truth_ray_box_range_residual_m':stats(range_residuals),
                       'valid_rays_without_analytic_box_hit':predicted_missing,'truth_z_min_m':min(z_truth),'truth_z_max_m':max(z_truth),
                       'truth_path_m':path,'truth_net_displacement_m':net,'max_truth_step_m':max(step_distances),'truth_yaw_span_rad':yaw_span,
                       'encoder_vs_truth_position_error_m':stats(position_error),'encoder_vs_truth_yaw_error_rad':stats(yaw_error),
                       'final_position_error_m':position_error[-1],'final_yaw_error_rad':yaw_error[-1],'max_tilt_deg':math.degrees(max(tilts)),
                       'min_circle_0p12_clearance_m':min(clearance),'obstacle_contact_points':contact_hits,'floor_or_other_contact_points':total_contacts,
                       'final_half_second_max_xy_speed_m_s':stop_v,'final_half_second_max_yaw_speed_rad_s':stop_w},
            'largest_surface_residuals':[v[2] for v in sorted(surface_outliers,reverse=True)],
            'largest_first_hit_range_residuals':[v[2] for v in sorted(range_outliers,reverse=True)],
            'surface_residual_counts_over_thresholds':{k:{str(threshold):sum(d>threshold for d in v) for threshold in [.05,.1,.25,.5]} for k,v in residuals.items()},
            'checkpoint_scans':scan_checkpoints,'initial_ros_messages_missing':{'encoder_stamps':sorted(set(ei)-{v['stamp_ns'] for v in enc_ros}),
                        'truth_stamps':sorted(set(ti)-{v['stamp_ns'] for v in truth_ros})},
            'tolerances':{'same_data_recalculation_m_or_matrix':TOL,'final_stop_speed_m_s':.005,'final_stop_yaw_rad_s':.005,
                          'note':'Audit diagnostics, not professor requirements or physical safety specifications.'},
            'source_sha256':hashes,'method':'stdlib-only alternate midpoint-sinc encoder integration, matrix projection of all valid points, analytic surfaces and rays; no executor imports',
            'limitations':['No SLAM, loop closure, global localization, or real-world validation.',
                           'Odometry is planar encoder integration with the preserved official calibration; truth is an independent evaluation reference.',
                           'LiDAR is a noise-zero fixed-render snapshot with time_increment zero; no physical sequential-scan deskew was tested.',
                           'The capture has no intentionally corrupted scans, clock resets, or TF-loss injections; those guards were reviewed in code only.',
                           'Surface residual is distance to known XY boundaries, not occupied/free-space accuracy or absolute mapping accuracy.',
                           'Rendering/cylindrical reprojection, depth precision, body tilt and wheel odometry contribute residuals even with configured noise zero.',
                           'Repeated visits to the same surface at different acquisition times are valid distinct observations; no geographic deduplication is claimed.']}
    (ROOT/'AUDITORIA_INDEPENDENTE.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf8')
    print(json.dumps({'all_passed':report['all_passed'],'check_count':len(checks),'failed_checks':[c for c in checks if not c['passed']],
                      'counts':report['counts'],'metrics':report['metrics']},indent=2))
    return 0 if report['all_passed'] else 1

if __name__=='__main__':raise SystemExit(main())
