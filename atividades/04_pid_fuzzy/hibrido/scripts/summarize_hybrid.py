#!/usr/bin/env python3
import csv,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def rows(path):return [json.loads(line) for line in path.read_text().splitlines() if line]
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def writecsv(path,data):
    with path.open('w',newline='') as handle:
        w=csv.DictWriter(handle,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
def clearance(x,y,o,radius):return math.hypot(max(abs(x-o['center'][0])-o['size'][0]/2,0),max(abs(y-o['center'][1])-o['size'][1]/2,0))-radius
def in_box(p,o):return all(abs(p[i]-o['center'][i])<=o['size'][i]/2+1e-6 for i in range(3))
def main():
    selected=json.loads((ROOT/'resultados/selected_runs.json').read_text());summaries=[]
    for name,relative in selected.items():
        run=ROOT/relative;out=ROOT/'resultados'/name;out.mkdir(exist_ok=True)
        cfg=json.loads((run/'scenario.json').read_text());controller=json.loads((run/'controller_summary.json').read_text());execution=json.loads((run/'execution.json').read_text());origin=json.loads((run/'odom_origin.json').read_text())
        enc=rows(run/'encoders_native.jsonl');truth=rows(run/'truth_native.jsonl');by_stamp={r['stamp_ns']:r for r in truth};steps=rows(run/'hybrid_steps.jsonl');commands=rows(run/'commands.jsonl');events=rows(run/'events.jsonl');odom=rows(run/'odom.jsonl');scans=rows(run/'scans.jsonl');acquisitions=rows(run/'sensor_acquisitions.jsonl')
        x0,y0=origin['truth_world_position'][:2];yaw0=origin['truth_world_yaw'];c,s=math.cos(yaw0),math.sin(yaw0);goal=cfg['target_odom_xy'];trajectory=[]
        for e in enc:
            t=by_stamp[e['stamp_ns']];dx,dy=t['x']-x0,t['y']-y0;x,y=c*dx+s*dy,-s*dx+c*dy
            trajectory.append({'t_sim':e['t_sim'],'stamp_ns':e['stamp_ns'],'odom_x':e['odom_x'],'odom_y':e['odom_y'],'odom_yaw':e['odom_yaw'],'truth_x':x,'truth_y':y,'truth_yaw':wrap(t['yaw']-yaw0),'rho':math.hypot(goal[0]-e['odom_x'],goal[1]-e['odom_y']),'truth_rho':math.hypot(goal[0]-x,goal[1]-y),'truth_v':t['actual_v'],'truth_w':t['actual_w'],'position_drift_m':math.hypot(x-e['odom_x'],y-e['odom_y']),'applied_v':t['applied_v'],'applied_w':t['applied_w'],'conservative_clearance_m':min((clearance(t['x'],t['y'],o,cfg['conservative_base_radius_m']) for o in cfg['obstacles']),default=None)})
        trajectory_by={r['stamp_ns']:r for r in trajectory};telemetry=[]
        for step in steps:
            t=trajectory_by[step['stamp_ns']];row={'t_sim':step['t_sim'],'stamp_ns':step['stamp_ns'],'dt_origin_stamp_ns':step['dt_origin_stamp_ns'],'dt':step['dt'],'mode':step['mode'],'state':step['state'],'target_x':goal[0],'target_y':goal[1],'odom_x':step['odom']['x'],'odom_y':step['odom']['y'],'odom_yaw':step['odom']['yaw'],'truth_x':t['truth_x'],'truth_y':t['truth_y'],'truth_yaw':t['truth_yaw'],'rho':step['rho'],'alpha':step['alpha'],'truth_rho':t['truth_rho'],'v_command':step['v'],'w_command':step['w'],'truth_v':t['truth_v'],'truth_w':t['truth_w'],'scan_id':step['scan_id'],'scan_stamp_ns':step['scan_stamp_ns'],'front':step['scan_sectors']['front'],'left':step['scan_sectors']['left'],'right':step['scan_sectors']['right'],'corridor_clear':step['corridor']['clear'],'corridor_blocked_points':len(step['corridor']['blocked_indices']),'turn_sign':step['turn_sign'],'scan_age_sim_s':step['scan_age_sim_s'],'scan_age_wall_s':step['scan_age_wall_s'],'conservative_clearance_m':t['conservative_clearance_m']}
            for axis in ['linear','angular']:
                for field in ['p','i','d','integral_before','integral_after','derivative_filtered','sum','output','antiwindup']:row[axis+'_'+field]=None if step[axis] is None else step[axis][field]
                for field in ['area','first_moment','defuzzified']:row['fuzzy_'+axis+'_'+field]=None if step['fuzzy'] is None else step['fuzzy'][axis][field]
            telemetry.append(row)
        writecsv(out/'trajectory.csv',trajectory);writecsv(out/'telemetry.csv',telemetry)
        terminal=next(e for e in events if e['event']=='terminal');terminal_time=terminal['clock_sim_s'];last_half=[t for t in truth if t['t_sim']>=truth[-1]['t_sim']-.5];after=[cmd for cmd in commands if cmd['monotonic']>=terminal['monotonic']];settling=[step for step in steps if step['state']=='SETTLING'];last=trajectory[-1];transitions=[e for e in events if e['event']=='mode_change']
        actual_contact_points=[p for t in truth for p in t['contacts']];obstacle_contacts=[p for p in actual_contact_points if any(in_box(p['point'],o) for o in cfg['obstacles'])]
        avoid_steps=[step for step in steps if step['mode']=='AVOID'];avoid_movement=0.
        for a,b in zip(steps,steps[1:]):
            if a['mode']=='AVOID':ta,tb=trajectory_by[a['stamp_ns']],trajectory_by[b['stamp_ns']];avoid_movement+=math.hypot(tb['truth_x']-ta['truth_x'],tb['truth_y']-ta['truth_y'])
        metrics={'target_error_odom_final_m':last['rho'],'target_error_truth_final_m':last['truth_rho'],'position_drift_final_m':last['position_drift_m'],'truth_path_length_m':sum(math.hypot(b['truth_x']-a['truth_x'],b['truth_y']-a['truth_y']) for a,b in zip(trajectory,trajectory[1:])),
          'truth_yaw_travel_rad':sum(abs(wrap(b['truth_yaw']-a['truth_yaw'])) for a,b in zip(trajectory,trajectory[1:])),
          'terminal_t_sim_s':terminal_time,'time_from_first_control_to_terminal_s':terminal_time-steps[0]['t_sim'],'final_t_sim_s':truth[-1]['t_sim'],'settle_observed_s':0 if len(settling)<2 else settling[-1]['t_sim']-settling[0]['t_sim'],
          'final_half_second_max_xy_speed_m_s':max(math.hypot(t['velocity_world'][0],t['velocity_world'][1]) for t in last_half),'final_half_second_max_yaw_speed_rad_s':max(abs(t['velocity_world'][5]) for t in last_half),
          'min_conservative_clearance_m':min((r['conservative_clearance_m'] for r in trajectory if r['conservative_clearance_m'] is not None),default=None),'obstacle_contact_points':len(obstacle_contacts),'all_contact_points':len(actual_contact_points),'max_tilt_deg':max(math.degrees(math.acos(max(-1,min(1,t['orientation_matrix'][8])))) for t in truth),
          'max_command_v_m_s':max(abs(cmd['v']) for cmd in commands),'max_command_w_rad_s':max(abs(cmd['w']) for cmd in commands),'max_applied_wheel_speed_rad_s':max(max(abs(t['wheel_left_rad_s']),abs(t['wheel_right_rad_s'])) for t in truth),
          'hybrid_steps':len(steps),'pid_steps':sum(step['linear'] is not None for step in steps),'fuzzy_steps':sum(step['fuzzy'] is not None for step in steps),'emergency_steps':sum(step.get('emergency_override',False) for step in steps),'native_encoder_steps':len(enc),'ros_odom_messages':len(odom),'native_scan_acquisitions':len(acquisitions),'received_scans':len(scans),'accepted_scans':sum(scan['accepted_for_control'] for scan in scans),
          'max_scan_age_sim_s':max(step['scan_age_sim_s'] for step in steps),'max_scan_age_wall_s':max(step['scan_age_wall_s'] for step in steps),'mode_transitions':transitions,'avoid_path_length_m':avoid_movement}
        terminal_ns=round(terminal_time*1e9)
        after_truth=[t for t in truth if t['stamp_ns']>=terminal_ns]
        first_applied_zero=next(t for t in after_truth if t['applied_v']==0 and t['applied_w']==0)
        stable_start=None
        for candidate in after_truth:
            window=[t for t in truth if candidate['stamp_ns']<=t['stamp_ns']<=candidate['stamp_ns']+500000000]
            if window and window[-1]['stamp_ns']-candidate['stamp_ns']>=500000000 and all(math.hypot(t['velocity_world'][0],t['velocity_world'][1])<.005 and abs(t['velocity_world'][5])<.005 for t in window):
                stable_start=candidate;break
        metrics.update({'first_applied_zero_after_terminal_clock_s':(first_applied_zero['stamp_ns']-terminal_ns)*1e-9,'physical_stable_window_start_after_terminal_clock_s':None if stable_start is None else (stable_start['stamp_ns']-terminal_ns)*1e-9,'physical_path_after_terminal_clock_m':sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(after_truth,after_truth[1:])),'stop_latency_reference':'last received simulator /clock recorded at terminal; includes transport/scheduling, not pure mechanical latency'})
        checks=[]
        def check(label,value):checks.append({'name':label,'passed':bool(value)})
        check('expected_terminal',controller['terminal']==cfg['expected_terminal'] and execution['result_code']==0)
        check('positive_measured_dt',all(0<step['dt']<=cfg['max_control_dt_s'] and abs(step['dt']-(step['stamp_ns']-step['dt_origin_stamp_ns'])*1e-9)<1e-12 for step in steps))
        check('command_limits',all(0<=cmd['v']<=.15 and abs(cmd['w'])<=.8 for cmd in commands))
        check('wheel_limits',metrics['max_applied_wheel_speed_rad_s']<=6.67)
        check('all_step_scans_recorded',{step['scan_id'] for step in steps}<={scan['scan_id'] for scan in scans if scan['accepted_for_control']})
        check('only_fresh_scans_used',metrics['max_scan_age_sim_s']<=cfg['scan_stale_sim_s'] and metrics['max_scan_age_wall_s']<=cfg['scan_stale_wall_s'])
        check('terminal_commands_zero',bool(after) and all(cmd['v']==0 and cmd['w']==0 for cmd in after))
        check('post_terminal_observation',truth[-1]['t_sim']-terminal_time>=1.)
        check('physical_stop_observed',metrics['final_half_second_max_xy_speed_m_s']<.005 and metrics['final_half_second_max_yaw_speed_rad_s']<.005)
        check('no_geometrically_associated_obstacle_contacts',len(obstacle_contacts)==0)
        if cfg['obstacles']:check('minimum_body_clearance',metrics['min_conservative_clearance_m']>=cfg['minimum_diagnostic_clearance_m'])
        if cfg['expected_terminal']=='ARRIVED':
            check('odom_tolerance',last['rho']<=cfg['rho_tolerance_m']);check('truth_diagnostic_tolerance',last['truth_rho']<=cfg['truth_diagnostic_tolerance_m']);check('settled_at_goal',metrics['settle_observed_s']>=cfg['settle_s'] and all(step['rho']<=cfg['rho_tolerance_m'] for step in settling))
        if name.startswith('avoid_'):
            entries=[e for e in transitions if e['mode']=='AVOID'];exits=[e for e in transitions if e['mode']=='PID']
            check('entered_and_returned_from_avoid',bool(entries) and bool(exits));check('expected_side_observed',entries and entries[0]['turn_sign']==cfg['expected_turn_sign']);check('actual_motion_during_avoid',avoid_movement>.3);check('fuzzy_inference_used',metrics['fuzzy_steps']>10);check('pid_returned_after_avoid',any(step['linear'] is not None and step['t_sim']>exits[-1]['t_sim'] for step in steps) if exits else False)
        if name=='free':check('free_remained_pid',not transitions and metrics['fuzzy_steps']==0)
        if name in ['scan_loss','odom_loss']:
            channel=name.split('_')[0];injection=next(e for e in events if e['event']=='injected_'+channel+'_loss');input_rows=scans if channel=='scan' else odom;accepted=[r for r in input_rows if r['accepted_for_control'] and r['received_monotonic']<=terminal['monotonic']]
            metrics['watchdog_trigger']=terminal['trigger'];metrics['first_stop_latency_wall_s']=after[0]['monotonic']-accepted[-1]['received_monotonic'];metrics['injection_header_t_sim_s']=injection['received_stamp_ns']*1e-9;metrics['injection_last_clock_sim_s']=injection['clock_sim_s'];before=[t for t in trajectory if t['t_sim']<=metrics['injection_header_t_sim_s']];metrics['displacement_before_injection_m']=math.hypot(before[-1]['truth_x'],before[-1]['truth_y'])
            check('fault_after_motion',metrics['displacement_before_injection_m']>.1);check('watchdog_latency_bounded',metrics['first_stop_latency_wall_s']<=cfg[channel+'_stale_wall_s']+.15)
        if name=='short_timeout':check('timeout_before_goal',last['rho']>cfg['rho_tolerance_m'])
        summary={'name':name,'selected_run':relative,'target_odom_xy':goal,'expected_terminal':cfg['expected_terminal'],'terminal':controller['terminal'],'passed':all(c['passed'] for c in checks),'metrics':metrics,'checks':checks,'configuration':cfg};(out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n');summaries.append(summary)
    summary={'exercise':'A05-3 / SRI5 p19','all_passed':len(summaries)==6 and all(s['passed'] for s in summaries),'scenarios':summaries,'feedback':'wheel encoder odometry and native LiDAR; truth evaluation only','limits':['Reactive latest scan and current odom without motion compensation; timestamps and ages preserved.','Known static obstacle cases are not a universal collision-avoidance or stability proof.','Point-corridor visibility is limited to the measured sensor range.']};(ROOT/'resultados/summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n');print(json.dumps({'all_passed':summary['all_passed'],'scenarios':[{'name':s['name'],'passed':s['passed'],'metrics':s['metrics'],'failures':[c for c in s['checks'] if not c['passed']]} for s in summaries]},indent=2))
if __name__=='__main__':main()
