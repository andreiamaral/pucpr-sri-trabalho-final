"""Independent read-only telemetry audit. No imports of controller/driver/runner."""
import bisect
import hashlib
import json
import math
import re
import statistics
from collections import Counter
from pathlib import Path
from datetime import datetime, timezone

BASE = Path(__file__).resolve().parent
STABLE_SPEED_M_S = .005
STABLE_DRIFT_M = .001


def docs(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def real(raw):
    return float(raw) if isinstance(raw, (int, float)) else {'NaN':math.nan,'Infinity':math.inf,'-Infinity':-math.inf}[raw]


def measured_sectors(scan):
    out = {'front':[], 'left':[], 'right':[]}
    for i, raw in enumerate(scan['ranges']):
        theta = real(scan['angle_min']) + i*real(scan['angle_increment'])
        deg = math.degrees(math.atan2(math.sin(theta),math.cos(theta)))
        distance = real(raw)
        if distance == math.inf:
            distance = real(scan['range_max'])
        elif not math.isfinite(distance) or not real(scan['range_min']) <= distance <= real(scan['range_max']):
            continue
        for key, lo, hi in [('front',-25,25),('left',30,110),('right',-110,-30)]:
            if lo <= deg <= hi:
                out[key].append(distance)
    return {key:min(values) if values else None for key,values in out.items()}


def box_distance_xy(point, obstacle):
    dx = abs(point[0]-obstacle['center'][0])-obstacle['size'][0]/2
    dy = abs(point[1]-obstacle['center'][1])-obstacle['size'][1]/2
    if dx <= 0 and dy <= 0:
        return max(dx,dy)
    return math.hypot(max(dx,0),max(dy,0))


def initial_ideal_sectors(scan, obstacles):
    # Initial base pose is approximately the origin with zero yaw, before motion.
    # Intersect all known boxes: a side wall can lie inside the +/-25 degree front sector.
    ideal=dict(scan);ranges=[]
    for i in range(len(scan['ranges'])):
        angle=real(scan['angle_min'])+i*real(scan['angle_increment'])
        direction=(math.cos(angle),math.sin(angle)); origin=(-.03,0)
        nearest=math.inf
        for obstacle in obstacles:
            entry,leave=-math.inf,math.inf
            for j in (0,1):
                lo=obstacle['center'][j]-obstacle['size'][j]/2-origin[j]
                hi=obstacle['center'][j]+obstacle['size'][j]/2-origin[j]
                if abs(direction[j])<1e-14:
                    if not lo<=0<=hi:leave=-math.inf
                    continue
                a,b=lo/direction[j],hi/direction[j]
                entry=max(entry,min(a,b));leave=min(leave,max(a,b))
            if leave>=entry and entry>=0:nearest=min(nearest,entry)
        ranges.append(nearest if real(scan['range_min'])<=nearest<=real(scan['range_max']) else 'Infinity')
    ideal['ranges']=ranges
    return measured_sectors(ideal)


def audit(folder):
    conf=json.loads((folder/'config.json').read_text())
    truth=docs(folder/'ground_truth.jsonl'); scans=docs(folder/'scans.jsonl'); commands=docs(folder/'commands.jsonl')
    events=json.loads((folder/'events.json').read_text())
    execution=json.loads((folder/'execution.json').read_text())
    if not truth or not commands:
        return {'folder':str(folder.relative_to(BASE)),'scenario':conf['name'],'passed':False,'reason':'Missing observed trajectory or commands.'}
    times=[p['t_sim'] for p in truth]
    world=(folder/'scenario.wbt').read_text(encoding='utf-8')
    geometry_matches=True
    for obstacle in conf['obstacles']:
        match=re.search(r'DEF '+obstacle['name'].upper()+r' Solid\s*\{\s*translation\s+([^a-zA-Z{}]+).*?geometry Box\s*\{\s*size\s+([^{}]+)',world,re.S)
        geometry_matches=geometry_matches and bool(match) and list(map(float,match.group(1).split()))==obstacle['center'] and list(map(float,match.group(2).split()))==obstacle['size']
    positions=[(p['position'][0],p['position'][1]) for p in truth]
    path=sum(math.dist(a,b) for a,b in zip(positions,positions[1:]))
    speeds=[math.hypot(p['velocity_world'][0],p['velocity_world'][1]) for p in truth]
    tilts=[math.acos(max(-1,min(1,p['orientation_matrix'][8]))) for p in truth]
    # 0.114206 is a conservative upright envelope from GEOMETRIA_BURGER.json.
    # All collision points lie below 0.21 m relative to this model's base.
    tilted_bound=.114206+.21*math.sin(max(tilts))
    radius=conf['conservative_base_radius_m']
    clearance=[min((box_distance_xy(pt,o)-radius for o in conf['obstacles']),default=math.inf) for pt in positions]
    geo_contacts=[]
    contact_count=0; max_z=-math.inf; max_count=0
    for p in truth:
        max_count=max(max_count,len(p['contacts']))
        assert len(p['contacts']) == p['contact_total_count']
        for contact in p['contacts']:
            contact_count+=1; xyz=contact['point'];max_z=max(max_z,xyz[2])
            for o in conf['obstacles']:
                if all(abs(xyz[j]-o['center'][j]) <= o['size'][j]/2+.001 for j in range(3)):
                    geo_contacts.append({'t_sim':p['t_sim'],'obstacle':o['name'],'point':xyz})
    accepted=[s for s in scans if s['accepted_for_control']]
    scan_times=[s['received_wall_elapsed'] for s in accepted]
    sector_errors=[]; scan_age_errors=[]; state_errors=[]
    for c in commands:
        i=bisect.bisect_right(scan_times,c['wall_elapsed'])-1
        if i>=0:
            expected=measured_sectors(accepted[i])
            for key in expected:
                a,b=expected[key],c['sectors'][key]
                if (a is None)!=(b is None) or (a is not None and abs(a-b)>1e-9):
                    sector_errors.append({'wall':c['wall_elapsed'],'sector':key,'expected':a,'recorded':b})
            age=c['wall_elapsed']-scan_times[i]
            if c['scan_age'] is None or abs(age-c['scan_age'])>1e-8:
                scan_age_errors.append({'wall':c['wall_elapsed'],'expected':age,'recorded':c['scan_age']})
        v,w=c['v'],c['w'];state=c['state'];s=c['sectors']
        if state=='ADVANCE': okay=abs(v-.15)<1e-12 and abs(w)<1e-12 and s['front'] is not None and s['front']>.60
        elif state=='TURN_LEFT': okay=abs(v)<1e-12 and abs(w-.65)<1e-12 and s['front'] is not None and s['front']<.85
        elif state=='TURN_RIGHT': okay=abs(v)<1e-12 and abs(w+.65)<1e-12 and s['front'] is not None and s['front']<.85
        else: okay=abs(v)<1e-12 and abs(w)<1e-12
        if not okay:state_errors.append(c)
    turn_entries=[e for e in events if e.get('event')=='state_change' and e.get('to') in ['TURN_LEFT','TURN_RIGHT']]
    decision_ok=all(e['sectors']['front']<=.60 and ((e['to']=='TURN_LEFT')==(e['sectors']['left']>=e['sectors']['right'])) for e in turn_entries)
    forward_speeds=[p['actual_v'] for p in truth if p['applied_v']>.1]
    turning_speeds=[p['actual_w'] for p in truth if abs(p['applied_w'])>.1]
    wheel_consistency=max(max(abs(p['wheel_left_rad_s']-(p['applied_v']-.08*p['applied_w'])/.033),abs(p['wheel_right_rad_s']-(p['applied_v']+.08*p['applied_w'])/.033)) for p in truth)
    tail=[p for p in truth if p['t_sim']>=times[-1]-.5]
    tail_speed=max(math.hypot(p['velocity_world'][0],p['velocity_world'][1]) for p in tail)
    tail_yaw_speed=max(abs(p['velocity_world'][5]) for p in tail)
    tail_drift=max(math.dist((p['x'],p['y']),(tail[0]['x'],tail[0]['y'])) for p in tail)
    stopped=tail_speed<STABLE_SPEED_M_S and tail_yaw_speed<.005 and tail_drift<STABLE_DRIFT_M and all(abs(p['applied_v'])<1e-12 and abs(p['applied_w'])<1e-12 for p in tail)
    checks={'execution_exit_zero':execution.get('result_code')==0,
            'obstacle_config_matches_executed_world':geometry_matches,
            'wheel_commands_match_model_dimensions':wheel_consistency<1e-12,
            'truth_timestamps_strictly_increasing':all(b>a for a,b in zip(times,times[1:])),
            'reported_scan_frame_and_negative_increment':bool(scans) and all(s['header']['frame_id']=='LDS-01' and real(s['angle_increment'])<0 for s in scans),
            'scan_sectors_recomputed':not sector_errors,'reception_ages_recomputed':not scan_age_errors,
            'commands_follow_declared_modes':not state_errors,'turn_entry_direction_follows_scan':decision_ok,
            'footprint_bound_covers_observed_tilt':tilted_bound<=radius,
            'no_geometric_obstacle_contacts_recorded':not geo_contacts,
            'positive_sampled_circle_clearance':min(clearance)>0,
            'final_observed_stop':stopped}
    names=[c['state'] for c in commands]
    if conf['name']=='free':checks['free_forward_without_turn']=path>.5 and not turn_entries
    if conf['name'].startswith('front_exit'):
        checks['expected_turn_observed']=any(e['to']==conf['expected_turn'] for e in turn_entries)
        checks['passed_front_obstacle_with_footprint']=max(p['x'] for p in truth)>1.62
        checks['advance_resumed_after_turn']=any(c['state']=='ADVANCE' and c['wall_elapsed']>turn_entries[0]['wall_elapsed'] for c in commands) if turn_entries else False
        initial=measured_sectors(scans[0]);ideal=initial_ideal_sectors(scans[0],conf['obstacles'])
        checks['initial_scan_orientation_matches_known_geometry']=all(abs(initial[k]-ideal[k])<.03 for k in initial)
        checks['observed_rotation_matches_turn_command']=bool(turning_speeds) and (statistics.median(turning_speeds)>.3 if conf['expected_turn']=='TURN_LEFT' else statistics.median(turning_speeds)<-.3)
    loss={}
    if conf['name']=='scan_loss':
        inject=[e for e in events if e['event']=='injected_scan_loss']
        stale=[e for e in events if e.get('to')=='STALE_SCAN_STOP']
        checks['loss_injected_after_actual_movement']=bool(inject) and max((math.dist(positions[0],(p['x'],p['y'])) for p in truth if p['t_sim']<=inject[0]['t_sim']),default=0)>.2
        checks['stale_stop_observed']=bool(stale)
        if stale:
            loss={'injection':inject[0] if inject else None,'first_stale':stale[0],
                  'age_of_last_accepted_scan_at_stop_wall_s':stale[0]['scan_age']}
            checks['watchdog_within_half_second_plus_two_cycles']=.5<stale[0]['scan_age']<=.60
            post=[p for p in truth if p['t_sim']>=stale[0]['t_sim']+.3]
            loss['max_speed_after_stale_plus_point3_sim_s']=max((math.hypot(p['velocity_world'][0],p['velocity_world'][1]) for p in post),default=None)
            checks['stale_stop_sustained']=bool(post) and all(abs(p['applied_v'])<1e-12 and abs(p['applied_w'])<1e-12 for p in post)
    if conf['name']=='no_initial_scan':checks['never_moved_without_initial_scan']=len(accepted)==0 and all(c['v']==0 and c['w']==0 for c in commands) and path<.01
    return {'folder':str(folder.relative_to(BASE)), 'scenario':conf['name'],'passed':all(checks.values()),'checks':checks,
            'source_hashes':{p.name:sha(p) for p in [folder/'ground_truth.jsonl',folder/'scans.jsonl',folder/'commands.jsonl',folder/'events.json',folder/'config.json',folder/'scenario.wbt',folder/'controller_summary.json',folder/'execution.json',folder.parent/'scripts/reactive_controller.py',folder.parent/'scripts/wheel_driver.py']},
            'truth_samples':len(truth),'scan_messages':len(scans),'accepted_scan_messages':len(accepted),'commands':len(commands),
            'path_length_m':path,'net_displacement_m':math.dist(positions[0],positions[-1]),'x_max_m':max(p['x'] for p in truth),
            'min_circle_clearance_m':None if not conf['obstacles'] else min(clearance),
            'max_sample_interval_s':max(b-a for a,b in zip(times,times[1:])),
            'max_tilt_deg':math.degrees(max(tilts)),'tilt_adjusted_conservative_radius_bound_m':tilted_bound,
            'raw_contact_points_observed':contact_count,'max_contacts_per_sample':max_count,'max_contact_height_m':max_z,
            'geometric_obstacle_contact_count':len(geo_contacts),'geometric_obstacle_contacts_first10':geo_contacts[:10],
            'final_half_second_max_xy_speed_m_s':tail_speed,'final_half_second_drift_m':tail_drift,
            'final_half_second_max_abs_yaw_speed_rad_s':tail_yaw_speed,
            'first_scan_sectors':measured_sectors(scans[0]) if scans else None,
            'first_scan_ideal_sectors':initial_ideal_sectors(scans[0],conf['obstacles']) if scans and conf['obstacles'] else None,
            'observed_forward_speed_median_m_s':statistics.median(forward_speeds) if forward_speeds else None,
            'observed_forward_speed_min_max_m_s':[min(forward_speeds),max(forward_speeds)] if forward_speeds else None,
            'observed_turn_speed_median_rad_s':statistics.median(turning_speeds) if turning_speeds else None,
            'command_state_counts':dict(Counter(names)),'turn_entries':turn_entries,'loss_test':loss,
            'errors':{'sector':sector_errors[:10],'scan_age':scan_age_errors[:10],'command_state':state_errors[:10]},
            'clock_domains':{'laser_header_first':scans[0]['header']['stamp'] if scans else None,'ground_truth_first_sim_s':times[0],
                            'control_and_reception':'monotonic wall elapsed; never subtract LaserScan header epoch from simulator time'}}


def main():
    results=[]
    for execution in sorted(BASE.glob('attempts/*/*/execution.json')):
        folder=execution.parent
        required=['controller_summary.json','events.json','ground_truth.jsonl','scans.jsonl','commands.jsonl']
        if all((folder/name).is_file() for name in required):results.append(audit(folder))
    selection=json.loads((BASE/'resultados/selected_runs.json').read_text(encoding='utf-8'))
    latest={name:next(r for r in results if Path(r['folder'])==Path(folder)) for name,folder in selection.items()}
    executor=json.loads((BASE/'resultados/summary.json').read_text(encoding='utf-8'))
    comparison=[]
    for entry in executor['scenarios']:
        r=latest[entry['name']];m=entry['metrics'];metrics=[('path_length_m','path_length_m'),('net_displacement_m','net_displacement_m'),('max_tilt_deg','max_tilt_deg'),('min_conservative_clearance_m','min_circle_clearance_m')]
        agree=all((m[a] is None and r[b] is None) or (m[a] is not None and r[b] is not None and abs(m[a]-r[b])<1e-10) for a,b in metrics)
        hashes=all(sha(BASE/entry['folder']/name)==value for name,value in entry['source_hashes'].items())
        comparison.append({'scenario':entry['name'],'independent_metrics_agree':agree,'summary_source_hashes_current':hashes})
    required={'free','front_exit_left','front_exit_right','scan_loss','no_initial_scan'}
    report={'created_at_utc':datetime.now(timezone.utc).isoformat(),'method':'Independent stdlib recalc; controller and driver never imported.',
            'selection_rule':'Exact selection in resultados/selected_runs.json; earlier failed attempts preserved below.',
            'selection_sha256':sha(BASE/'resultados/selected_runs.json'),'executor_summary_comparison':comparison,
            'diagnostic_stop_thresholds':{'max_xy_speed_m_s':STABLE_SPEED_M_S,'max_abs_yaw_speed_rad_s':.005,'max_drift_m':STABLE_DRIFT_M,'window_sim_s':.5,'origin':'Audit diagnostic criteria, not professor or manufacturer thresholds.'},
            'all_five_latest_passed':set(latest)==required and all(r['passed'] for r in latest.values()) and all(c['independent_metrics_agree'] and c['summary_source_hashes_current'] for c in comparison),
            'latest_scenarios':{name:{'folder':r['folder'],'passed':r['passed'],'failed_checks':[k for k,v in r['checks'].items() if not v]} for name,r in latest.items()},
            'attempts':results,'limitations':['Clearance measured at recorded poses; not a continuous-time physical safety guarantee.','Contacts classified independently by overlap with obstacle boxes (1mm tolerance); floor contacts retained.','Watchdogs exercise reception loss; frozen/replayed timestamps and hard crashes not proven by these runs.','Model pose/geometry used only for evaluation; code review established LiDAR-only steering.','ROS LaserScan headers use a different clock from simulator ground truth in this setup.']}
    for filename in ('AUDITORIA_EXECUCAO.json','AUDITORIA_INDEPENDENTE.json'):
        (BASE/filename).write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'all_five_latest_passed':report['all_five_latest_passed'],'latest':report['latest_scenarios']},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
