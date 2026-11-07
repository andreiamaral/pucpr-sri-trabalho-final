#!/usr/bin/env python3
import csv,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def rows(path):return [json.loads(line) for line in path.read_text().splitlines() if line]
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def writecsv(path,data):
    with path.open('w',newline='') as handle:
        writer=csv.DictWriter(handle,fieldnames=list(data[0]));writer.writeheader();writer.writerows(data)
def main():
    selected=json.loads((ROOT/'resultados/selected_runs.json').read_text());summaries=[]
    for name,relative in selected.items():
        run=ROOT/relative;out=ROOT/'resultados'/name;out.mkdir(exist_ok=True)
        cfg=json.loads((run/'scenario.json').read_text());controller=json.loads((run/'controller_summary.json').read_text());execution=json.loads((run/'execution.json').read_text());origin=json.loads((run/'odom_origin.json').read_text())
        enc=rows(run/'encoders_native.jsonl');truth=rows(run/'truth_native.jsonl');by_stamp={r['stamp_ns']:r for r in truth};steps=rows(run/'pid_steps.jsonl');commands=rows(run/'commands.jsonl');events=rows(run/'events.jsonl');odom=rows(run/'odom.jsonl')
        x0,y0=origin['truth_world_position'][:2];yaw0=origin['truth_world_yaw'];c,s=math.cos(yaw0),math.sin(yaw0);goal=cfg['target_odom_xy'];trajectory=[]
        for e in enc:
            t=by_stamp[e['stamp_ns']];dx,dy=t['x']-x0,t['y']-y0;x,y=c*dx+s*dy,-s*dx+c*dy
            trajectory.append({'t_sim':e['t_sim'],'stamp_ns':e['stamp_ns'],'odom_x':e['odom_x'],'odom_y':e['odom_y'],'odom_yaw':e['odom_yaw'],'truth_x':x,'truth_y':y,'truth_yaw':wrap(t['yaw']-yaw0),'rho':math.hypot(goal[0]-e['odom_x'],goal[1]-e['odom_y']),'truth_rho':math.hypot(goal[0]-x,goal[1]-y),'truth_v':t['actual_v'],'truth_w':t['actual_w'],'position_drift_m':math.hypot(x-e['odom_x'],y-e['odom_y']),'applied_v':t['applied_v'],'applied_w':t['applied_w']})
        trajectory_by={r['stamp_ns']:r for r in trajectory};telemetry=[]
        for step in steps:
            t=trajectory_by[step['stamp_ns']];row={'t_sim':step['t_sim'],'stamp_ns':step['stamp_ns'],'dt_origin_stamp_ns':step['dt_origin_stamp_ns'],'dt':step['dt'],'state':step['state'],'target_x':goal[0],'target_y':goal[1],'odom_x':step['odom']['x'],'odom_y':step['odom']['y'],'odom_yaw':step['odom']['yaw'],'truth_x':t['truth_x'],'truth_y':t['truth_y'],'truth_yaw':t['truth_yaw'],'rho':step['rho'],'alpha':step['alpha'],'truth_rho':t['truth_rho'],'v_command':step['v'],'w_command':step['w'],'truth_v':t['truth_v'],'truth_w':t['truth_w']}
            for axis in ['linear','angular']:
                for field in ['p','i','d','integral_before','integral_candidate','integral_after','derivative_raw','derivative_filtered','sum','saturated','antiwindup']:
                    row[axis+'_'+field]=None if step[axis] is None else step[axis][field]
            telemetry.append(row)
        writecsv(out/'trajectory.csv',trajectory);writecsv(out/'telemetry.csv',telemetry)
        terminal_event=next(e for e in events if e['event']=='terminal');terminal_time=terminal_event['clock_sim_s'];last_half=[t for t in truth if t['t_sim']>=truth[-1]['t_sim']-.5];after_terminal=[c for c in commands if c['monotonic']>=terminal_event['monotonic']]
        settling=[step for step in steps if step['state']=='SETTLING'];last=trajectory[-1]
        metrics={'target_error_odom_final_m':last['rho'],'target_error_truth_final_m':last['truth_rho'],'position_drift_final_m':last['position_drift_m'],'truth_path_length_m':sum(math.hypot(b['truth_x']-a['truth_x'],b['truth_y']-a['truth_y']) for a,b in zip(trajectory,trajectory[1:])),
            'truth_yaw_travel_rad':sum(abs(wrap(b['truth_yaw']-a['truth_yaw'])) for a,b in zip(trajectory,trajectory[1:])),
            'terminal_t_sim_s':terminal_time,'final_t_sim_s':truth[-1]['t_sim'],'settle_observed_s':0 if len(settling)<2 else settling[-1]['t_sim']-settling[0]['t_sim'],
            'final_half_second_max_xy_speed_m_s':max(math.hypot(t['velocity_world'][0],t['velocity_world'][1]) for t in last_half),'final_half_second_max_yaw_speed_rad_s':max(abs(t['velocity_world'][5]) for t in last_half),
            'max_command_v_m_s':max(abs(c['v']) for c in commands),'max_command_w_rad_s':max(abs(c['w']) for c in commands),
            'max_applied_wheel_speed_rad_s':max(max(abs(t['wheel_left_rad_s']),abs(t['wheel_right_rad_s'])) for t in truth),
            'pid_steps':len(steps),'native_encoder_steps':len(enc),'ros_odom_messages':len(odom),'accepted_odom_messages':sum(r['accepted_for_control'] for r in odom),
            'term_abs_max':{axis:{term:max((abs(step[axis][term]) for step in steps if step[axis] is not None),default=0.) for term in ['p','i','d']} for axis in ['linear','angular']},
            'antiwindup_counts':{axis:{reason:sum(step[axis] is not None and step[axis]['antiwindup']==reason for step in steps) for reason in ['integrated','integral_limit','saturation_high','saturation_low','gate_frozen']} for axis in ['linear','angular']}}
        checks=[]
        def check(label,value):checks.append({'name':label,'passed':bool(value)})
        check('expected_terminal',controller['terminal']==cfg['expected_terminal'] and execution['result_code']==0)
        check('finite_positive_measured_dt',all(math.isfinite(step['dt']) and 0<step['dt']<=cfg['max_control_dt_s'] and abs(step['dt']-(step['stamp_ns']-step['dt_origin_stamp_ns'])*1e-9)<1e-12 for step in steps))
        check('command_limits',all(0<=c['v']<=cfg['pid_linear']['output_max'] and abs(c['w'])<=cfg['pid_angular']['output_max'] for c in commands))
        check('wheel_commands_below_official_limit',metrics['max_applied_wheel_speed_rad_s']<=6.67)
        check('zero_linear_during_alignment',all(step['v']==0 for step in steps if step['state']=='ALIGN'))
        check('terminal_commands_are_zero',bool(after_terminal) and all(c['v']==0 and c['w']==0 for c in after_terminal))
        check('post_terminal_observation_at_least_one_second',truth[-1]['t_sim']-terminal_time>=1.)
        check('physical_stop_observed',metrics['final_half_second_max_xy_speed_m_s']<.005 and metrics['final_half_second_max_yaw_speed_rad_s']<.005)
        check('actual_translation_before_terminal',metrics['truth_path_length_m']>.1)
        if cfg['expected_terminal']=='ARRIVED':
            check('odom_goal_tolerance',last['rho']<=cfg['rho_tolerance_m'])
            check('settle_duration_at_goal',metrics['settle_observed_s']>=cfg['settle_s'] and all(step['rho']<=cfg['rho_tolerance_m'] for step in settling))
            check('truth_diagnostic_tolerance',last['truth_rho']<=cfg['truth_diagnostic_tolerance_m'])
            if name=='behind':check('rear_goal_has_initial_rotation',steps[0]['state']=='ALIGN' and metrics['truth_yaw_travel_rad']>2.)
        if cfg['expected_terminal']=='ODOM_STALE':
            injection=next(e for e in events if e['event']=='injected_odom_loss');valid=[r for r in odom if r['accepted_for_control'] and r['received_monotonic']<=terminal_event['monotonic']]
            first_zero=next(c for c in after_terminal if c['v']==0 and c['w']==0)
            metrics['watchdog_trigger']=terminal_event['trigger'];metrics['last_accepted_odom_t_sim_s']=terminal_event['last_accepted_odom']['t_sim'];metrics['first_stop_latency_wall_s']=first_zero['monotonic']-valid[-1]['received_monotonic'];metrics['injection_t_sim_s']=injection['clock_sim_s']
            before=[t for t in trajectory if t['t_sim']<=injection['clock_sim_s']]
            metrics['displacement_before_injection_m']=math.hypot(before[-1]['truth_x'],before[-1]['truth_y'])
            check('loss_injected_after_motion',metrics['displacement_before_injection_m']>.1)
            check('no_post_injection_odom_accepted',all(not r['accepted_for_control'] for r in odom if r['received_monotonic']>=injection['monotonic']))
            check('watchdog_zero_latency_bounded',metrics['first_stop_latency_wall_s']<=.7)
        if cfg['expected_terminal']=='TIMEOUT':check('timeout_before_arrival',last['rho']>cfg['rho_tolerance_m'])
        summary={'name':name,'selected_run':relative,'target_odom_xy':goal,'expected_terminal':cfg['expected_terminal'],'terminal':controller['terminal'],'passed':all(c['passed'] for c in checks),'metrics':metrics,'checks':checks,'configuration':cfg}
        (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n');summaries.append(summary)
    summary={'exercise':'A05-1 / SRI5 p19','all_passed':len(summaries)==5 and all(s['passed'] for s in summaries),'scenarios':summaries,'feedback':'encoder odometry only; truth used exclusively for evaluation','limitations':['Fixed gains are choices for this simulated world, not professor-specified values or an optimal tuning claim.','No obstacle avoidance, Fuzzy, hybrid control or hardware validation.','Intentional odom loss rejects messages in the controller while producer remains active.']}
    (ROOT/'resultados/summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    print(json.dumps({'all_passed':summary['all_passed'],'scenarios':[{'name':s['name'],'passed':s['passed'],'metrics':s['metrics'],'failed':[c for c in s['checks'] if not c['passed']]} for s in summaries]},indent=2))

if __name__=='__main__':main()
