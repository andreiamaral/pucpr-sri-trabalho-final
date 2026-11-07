#!/usr/bin/env python3
import csv
import hashlib
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
SELECTED={
 'free':'attempts/20261018T180323Z/free',
 'front_exit_left':'attempts/20261018T180459Z/front_exit_left',
 'front_exit_right':'attempts/20261018T180459Z/front_exit_right',
 'scan_loss':'attempts/20261018T180722Z/scan_loss',
 'no_initial_scan':'attempts/20261018T180722Z/no_initial_scan'
}

def lines(path):return [json.loads(s) for s in path.read_text().splitlines() if s]
def length(rows):return sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(rows,rows[1:]))
def clearance(row,obstacle):
    c,s=obstacle['center'],obstacle['size']
    dx=max(abs(row['x']-c[0])-s[0]/2,0);dy=max(abs(row['y']-c[1])-s[1]/2,0)
    return math.hypot(dx,dy)-.12

def summarize(name,relative):
    folder=ROOT/relative
    truth=lines(folder/'ground_truth.jsonl');commands=lines(folder/'commands.jsonl');scans=lines(folder/'scans.jsonl')
    config=json.loads((folder/'config.json').read_text());events=json.loads((folder/'events.json').read_text());controller=json.loads((folder/'controller_summary.json').read_text());execution=json.loads((folder/'execution.json').read_text())
    state_events=[e for e in events if e['event']=='state_change']
    first_turn=next((e for e in state_events if e['to'].startswith('TURN_')),None)
    resume=next((e for e in state_events if e['to']=='ADVANCE' and first_turn and e['t_sim']>first_turn['t_sim']),None)
    min_clear=min((clearance(r,o) for r in truth for o in config['obstacles']),default=None)
    last=truth[-1];first=truth[0]
    metrics={'received_scans':len(scans),'accepted_scans':sum(s['accepted_for_control'] for s in scans),'truth_samples':len(truth),'command_samples':len(commands),
             'path_length_m':length(truth),'net_displacement_m':math.hypot(last['x']-first['x'],last['y']-first['y']),
             'final_pose_xyyaw':[last['x'],last['y'],last['yaw']],'max_x_m':max(r['x'] for r in truth),
             'min_conservative_clearance_m':min_clear,'conservative_base_radius_m':.12,
             'max_tilt_deg':max(math.degrees(math.acos(max(-1,min(1,r['orientation_matrix'][8])))) for r in truth),
             'max_contact_total_count':max(r['contact_total_count'] for r in truth),'max_contact_obstacle_count':max(r['contact_obstacle_count'] for r in truth),
             'expected_turn':config['expected_turn'],'observed_first_turn':first_turn['to'] if first_turn else None,
             'turn_start_sim_s':first_turn['t_sim'] if first_turn else None,'resume_sim_s':resume['t_sim'] if resume else None,
             'post_turn_path_m':length([r for r in truth if resume and r['t_sim']>=resume['t_sim']]),
             'final_actual_v_m_s':last['actual_v'],'final_actual_w_rad_s':last['actual_w'],'final_state':controller['last_state'],
             'scan_header_clock':'ROS system/wall epoch; not Webots sim time','ground_truth_clock':'Webots simulation seconds',
             'angle_increment_first':scans[0]['angle_increment'],'beams_per_scan':sorted({len(s['ranges']) for s in scans})}
    checks=[]
    def check(label,value):checks.append({'name':label,'passed':bool(value)})
    check('controller_exited_cleanly',execution['controller_exit_code']==0)
    check('real_ros_laserscans_received',len(scans)>10 and all(len(s['ranges'])==360 for s in scans))
    check('fixed_nominal_forward_or_zero',all(c['v'] in (0.0,.15) for c in commands))
    check('turn_commands_zero_linear',all(c['v']==0 for c in commands if c['state'].startswith('TURN_')))
    check('no_elevated_contacts_observed',metrics['max_contact_obstacle_count']==0)
    check('stationary_at_finish',abs(last['actual_v'])<.01 and abs(last['actual_w'])<.02 and commands[-1]['v']==0 and commands[-1]['w']==0)
    check('upright',metrics['max_tilt_deg']<5)
    if config['obstacles']:
        check('positive_conservative_clearance',min_clear>0)
        check('turn_toward_open_side',first_turn and first_turn['to']==config['expected_turn'])
        check('forward_motion_resumed',resume and metrics['post_turn_path_m']>.5)
        check('passed_rear_obstacle_plane_with_base_margin',metrics['max_x_m']>1.62)
    elif name=='free':
        check('free_progress',metrics['net_displacement_m']>.8 and abs(last['y'])<.1)
        check('no_turn_without_obstacle',first_turn is None)
    elif name=='scan_loss':
        injected=next(e for e in events if e['event']=='injected_scan_loss')
        stop=next((e for e in events if e['event']=='state_change' and e['to']=='STALE_SCAN_STOP'),None)
        metrics['injection_sim_s']=injected['t_sim'];metrics['injection_wall_s']=injected['wall_elapsed']
        metrics['watchdog_stop_latency_wall_s']=None if not stop else stop['wall_elapsed']-injected['wall_elapsed']
        before=[r for r in truth if r['t_sim']<=injected['t_sim']]
        metrics['path_before_injection_m']=length(before)
        if stop:
            after=[r for r in truth if r['t_sim']>=stop['t_sim']+.2]
            metrics['path_after_settling_m']=length(after)
            stop_commands=[c for c in commands if c['wall_elapsed']>=stop['wall_elapsed']]
            check('stop_command_persists',all(c['v']==0 and c['w']==0 for c in stop_commands))
            check('physical_stop_after_settling',metrics['path_after_settling_m']<.015)
        check('moved_before_loss',metrics['path_before_injection_m']>.25)
        check('watchdog_detected_loss',stop and 0<=metrics['watchdog_stop_latency_wall_s']<=.60)
    elif name=='no_initial_scan':
        check('no_scan_accepted',controller['accepted_scans']==0)
        check('zero_motion_commands',all(c['v']==0 and c['w']==0 for c in commands))
        check('no_initial_motion',metrics['path_length_m']<.01)
    result={'name':name,'folder':relative,'config':config,'metrics':metrics,'checks':checks,'passed':all(c['passed'] for c in checks),
            'source_hashes':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [folder/'scans.jsonl',folder/'ground_truth.jsonl',folder/'commands.jsonl',folder/'telemetry.csv',folder/'events.json',folder/'config.json',folder/'execution.json']}}
    (folder/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');return result

def main():
    results=[summarize(name,path) for name,path in SELECTED.items()]
    doc={'exercise':'SRI03 A03-2','simulator':'Webots R2025a','model':'official TurtleBot3Burger R2025a; local URI remapping only','scenarios':results,'all_passed':all(r['passed'] for r in results),'passed_checks':sum(c['passed'] for r in results for c in r['checks']),'total_checks':sum(len(r['checks']) for r in results),
         'excluded_attempts':[{'folder':'attempts/20261018T180459Z/scan_loss','reason':'Initial implementation mixed ROS epoch header with Webots time; loss triggered before motion, invalidates moved-before-loss criterion. Preserved and replaced by corrected run.'},{'folder':'attempts/20261018T180459Z/no_initial_scan','reason':'Superseded by corrected clock-labelled run; original preserved.'}],
         'limits':['Simulation only; no physical robot validation.','Ideal noise=0 scenario, no universal navigation guarantee.','Reactive avoidance has no destination or map and does not restore an original course.','Contact classification uses z>0.025m heuristic plus independent conservative geometric clearance.','Watchdog detects arrival loss, not replay/frozen header timestamps.']}
    out=ROOT/'resultados';out.mkdir(exist_ok=True)
    (out/'summary.json').write_text(json.dumps(doc,indent=2,allow_nan=False)+'\n')
    (out/'selected_runs.json').write_text(json.dumps(SELECTED,indent=2)+'\n')
    with (out/'metricas_cenarios.csv').open('w',newline='') as handle:
        columns=['name','passed','path_length_m','net_displacement_m','min_conservative_clearance_m','max_contact_obstacle_count','observed_first_turn','post_turn_path_m','max_x_m','max_tilt_deg','received_scans']
        writer=csv.DictWriter(handle,fieldnames=columns);writer.writeheader()
        for r in results:writer.writerow({c:r.get(c,r['metrics'].get(c)) for c in columns})
    print(json.dumps({'all_passed':doc['all_passed'],'checks':f"{doc['passed_checks']}/{doc['total_checks']}",'scenarios':[{r['name']:r['passed']} for r in results]},indent=2))

if __name__=='__main__':main()
