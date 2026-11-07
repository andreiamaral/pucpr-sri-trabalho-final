#!/usr/bin/env python3
"""Read-only independent PID experiment audit; stdlib, no executor imports or simulation."""
from pathlib import Path
from collections import Counter
import datetime,hashlib,json,math,re

ROOT=Path(__file__).resolve().parent
TOL=1e-9

def read(p):
    def bad(v):raise ValueError('Nonstandard JSON '+v)
    return json.loads(p.read_text(encoding='utf-8-sig'),parse_constant=bad)
def lines(p):
    return [json.loads(s,parse_constant=lambda v: (_ for _ in ()).throw(ValueError(v))) for s in p.read_text(encoding='utf-8-sig').splitlines() if s]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def stamp(v):return v['sec']*10**9+v['nanosec']
def wrap(v):return (v+math.pi)%(2*math.pi)-math.pi
def clamp(v,a,b):return min(max(v,a),b)
def stats(v):
    a=sorted(v)
    if not a:return None
    def pct(p):
        z=(len(a)-1)*p;i=int(z);return a[i]+(a[min(i+1,len(a)-1)]-a[i])*(z-i)
    return {'count':len(a),'min':a[0],'max':a[-1],'mean':sum(a)/len(a),'median':pct(.5),'p95':pct(.95)}
def nested_error(a,b):
    if isinstance(a,(float,int)) and not isinstance(a,bool):return abs(a-b)
    return 0. if a==b else math.inf
def pid_expected(error,dt,cfg,state,angular,enabled):
    integral,derivative,previous=state
    raw=0. if previous is None else (wrap(error-previous) if angular else error-previous)/dt
    beta=dt/(cfg['derivative_tau_s']+dt)
    filtered=0. if previous is None else (cfg['derivative_tau_s']*derivative+dt*raw)/(cfg['derivative_tau_s']+dt)
    p=cfg['kp']*error;d=cfg['kd']*filtered
    candidate_unbounded=integral+error*dt
    candidate=clamp(candidate_unbounded,-cfg['integral_limit'],cfg['integral_limit'])
    trial=p+cfg['ki']*candidate+d
    if not enabled:after=integral;reason='gate_frozen'
    elif error>0 and trial>cfg['output_max']:after=integral;reason='saturation_high'
    elif error<0 and trial<cfg['output_min']:after=integral;reason='saturation_low'
    else:after=candidate;reason='integral_limit' if candidate!=candidate_unbounded else 'integrated'
    i=cfg['ki']*after;total=p+i+d;output=clamp(total,cfg['output_min'],cfg['output_max']) if enabled else 0.
    values={'error':error,'dt':dt,'p':p,'i':i,'d':d,'integral_before':integral,'integral_candidate_unbounded':candidate_unbounded,
            'integral_candidate':candidate,'integral_after':after,'derivative_raw':raw,'derivative_filtered':filtered,'filter_beta':beta,
            'candidate_sum':trial,'sum':total,'output':output,'saturated':not cfg['output_min']<=total<=cfg['output_max'],
            'antiwindup':reason,'enabled':enabled}
    return values,(after,filtered,error)

def main():
    selected=read(ROOT/'resultados/selected_runs.json');protocol=read(ROOT/'resultados/predeclared_protocol.json')
    checks=[];metrics={};hashes={};counts={};pid_activity={'linear':{'i':0.,'d':0.},'angular':{'i':0.,'d':0.}}
    def check(name,ok,detail=None):
        row={'name':name,'passed':bool(ok)}
        if detail is not None:row['detail']=detail
        checks.append(row)
    check('five_prespecified_scenarios',set(selected)==set(protocol['scenarios'])=={'straight','diagonal','behind','odom_loss','short_timeout'})
    asset_manifest=read(ROOT/'assets/manifest.json')
    check('official_assets_hashes',all(sha(ROOT/a['path'])==a['local_sha256'] for a in asset_manifest))
    yaml=(ROOT/'assets/ros2control_source.yml').read_text();calib=read(ROOT/'assets/odometry_parameter_source.json')
    check('calibration_source_hash',sha(ROOT/'assets/ros2control_source.yml')==calib['sha256'])
    values={k:float(re.search(r'^\s*'+k+r':\s*([\d.]+)',yaml,re.M).group(1)) for k in ['wheel_radius','wheel_separation','wheel_separation_multiplier']}
    radius=values['wheel_radius'];nominal=values['wheel_separation'];separation=nominal*values['wheel_separation_multiplier']
    check('official_calibration_values',values=={'wheel_radius':.033,'wheel_separation':.16,'wheel_separation_multiplier':1.112})
    proto=next((ROOT/'assets').rglob('TurtleBot3Burger.proto')).read_text()
    wheel_limit=min(float(v) for v in re.findall(r'maxVelocity\s+([\d.]+)',proto))
    controller_hashes=set();driver_hashes=set()
    for name,relative in selected.items():
        folder=ROOT/relative;folder.resolve().relative_to(ROOT)
        cfg=read(folder/'scenario.json');execution=read(folder/'execution.json');origin=read(folder/'odom_origin.json')
        controller=read(folder/'controller_summary.json');odocfg=read(folder/'odometry_config.json');geometry=read(folder/'geometry.json')
        enc=lines(folder/'encoders_native.jsonl');truth=lines(folder/'truth_native.jsonl');odom=lines(folder/'odom.jsonl')
        enc_ros=lines(folder/'encoders_ros.jsonl');truth_ros=lines(folder/'truth_ros.jsonl');clocks=lines(folder/'clock.jsonl')
        tf=[v for row in lines(folder/'tf.jsonl') for v in row['transforms']]
        static=[v for row in lines(folder/'tf_static.jsonl') for v in row['transforms']]
        commands=lines(folder/'commands.jsonl');steps=lines(folder/'pid_steps.jsonl');events=lines(folder/'events.jsonl')
        prefix=name+': '
        expected_cfg={**protocol['base'],**protocol['scenarios'][name]}
        check(prefix+'configuration_matches_predeclared',all(cfg[k]==v for k,v in expected_cfg.items()))
        check(prefix+'protocol_declared_before_execution',datetime.datetime.fromisoformat(protocol['declared_utc'])<=datetime.datetime.fromisoformat(execution['started_utc']))
        check(prefix+'successful_process_and_expected_terminal',execution['result_code']==0 and controller['terminal']==cfg['expected_terminal'])
        check(prefix+'executed_snapshot_hashes',all(sha(folder/'scripts'/n)==h for n,h in execution['snapshot_hashes'].items()))
        check(prefix+'world_and_scenario_hashes',sha(folder/'scenario.wbt')==execution['world_sha256'] and sha(folder/'scenario.json')==execution['scenario_sha256'])
        controller_hashes.add(sha(folder/'scripts/pid_controller.py'));driver_hashes.add(sha(folder/'scripts/pid_odom_driver.py'))
        world=(folder/'scenario.wbt').read_text()
        check(prefix+'world_free_and_native_motion',geometry['obstacles']==[] and geometry['floor_size']==[14,14] and 'translation 0 0 0' in world and 'setSFVec3f' not in (folder/'scripts/pid_odom_driver.py').read_text())
        ei={r['stamp_ns']:r for r in enc};ti={r['stamp_ns']:r for r in truth};clockset={stamp(r['clock']) for r in clocks}
        check(prefix+'native_times_unique_regular',len(ei)==len(enc)==len(ti)==len(truth) and set(ei)==set(ti) and all(b['stamp_ns']-a['stamp_ns']==20_000_000 for a,b in zip(enc,enc[1:])))
        check(prefix+'native_origin_preserved',origin['stamp_ns']==enc[0]['stamp_ns'] and origin['initial_encoder_left_rad']==enc[0]['left_rad'] and origin['initial_encoder_right_rad']==enc[0]['right_rad'] and origin['truth_world_position']==truth[0]['position'] and origin['truth_world_yaw']==truth[0]['yaw'])
        check(prefix+'calibration_and_frames',odocfg['wheel_radius_m']==radius and odocfg['wheel_separation_effective_m']==separation and all(r['header']['frame_id']=='odom' and r['child_frame_id']=='base_link' for r in odom))
        check(prefix+'ros_native_encoder_truth_exact',all(r==ei[r['stamp_ns']] for r in enc_ros) and all(r==ti[r['stamp_ns']] for r in truth_ros))
        missing_encoder=sorted(set(ei)-{r['stamp_ns'] for r in enc_ros});first_ros=min(r['stamp_ns'] for r in enc_ros);last_ros=max(r['stamp_ns'] for r in enc_ros)
        ros_capture_gaps={'before_first_ros_stamp':[s for s in missing_encoder if s<first_ros],
                          'within_ros_span':[s for s in missing_encoder if first_ros<=s<=last_ros],
                          'after_last_ros_stamp':[s for s in missing_encoder if s>last_ros]}
        check(prefix+'no_internal_ros_encoder_gaps',not ros_capture_gaps['within_ros_span'])
        states={};x=y=angle=0.;previous=None;integration=[];deltas=[]
        for r in enc:
            ds=da=dt=dl=dr=0.
            if previous:
                dt=(r['stamp_ns']-previous['stamp_ns'])/1e9;dl=radius*(r['left_rad']-previous['left_rad']);dr=radius*(r['right_rad']-previous['right_rad'])
                ds=(dl+dr)/2;da=(dr-dl)/separation;half=da/2
                scale=1-half*half/6+half**4/120 if abs(half)<1e-8 else math.sin(half)/half
                x+=ds*scale*math.cos(angle+half);y+=ds*scale*math.sin(angle+half);angle+=da
            states[r['stamp_ns']]=(x,y,angle,ds/dt if dt else 0.,da/dt if dt else 0.)
            integration.extend([abs(x-r['odom_x']),abs(y-r['odom_y']),abs(angle-r['odom_yaw'])])
            deltas.extend(abs(v-r[k]) for k,v in [('dt_s',dt),('dl_m',dl),('dr_m',dr),('ds_m',ds),('dtheta_rad',da)])
            previous=r
        check(prefix+'encoder_arc_independent',max(integration)<=TOL and max(deltas)<=TOL)
        odom_errors=[]
        for r in odom:
            s=stamp(r['header']['stamp']);sx,sy,sa,sv,sw=states[s];p=r['pose']['pose']['position'];q=r['pose']['pose']['orientation'];tw=r['twist']['twist']
            odom_errors.extend([abs(p['x']-sx),abs(p['y']-sy),abs(q['z']-math.sin(sa/2)),abs(q['w']-math.cos(sa/2)),abs(tw['linear']['x']-sv),abs(tw['angular']['z']-sw)])
        check(prefix+'all_odometry_recalculated',max(odom_errors)<=TOL)
        tf_errors=[]
        for r in tf:
            s=stamp(r['header']['stamp']);sx,sy,sa,_,_=states[s];p=r['transform']['translation'];q=r['transform']['rotation']
            tf_errors.extend([abs(p['x']-sx),abs(p['y']-sy),abs(q['z']-math.sin(sa/2)),abs(q['w']-math.cos(sa/2))])
        check(prefix+'all_dynamic_tf_recalculated',max(tf_errors)<=TOL and all(r['header']['frame_id']=='odom' and r['child_frame_id']=='base_link' for r in tf))
        accepted={stamp(r['header']['stamp']):r for r in odom if r['accepted_for_control']}
        check(prefix+'pid_uses_accepted_odom_and_clock',all(r['stamp_ns'] in accepted and r['stamp_ns'] in clockset for r in steps) and len({r['stamp_ns'] for r in steps})==len(steps))
        check(prefix+'valid_control_dt',all(0<r['dt']<=cfg['max_control_dt_s'] and r['dt_origin_stamp_ns'] in accepted and abs((r['stamp_ns']-r['dt_origin_stamp_ns'])/1e9-r['dt'])<=TOL for r in steps) and all(b['dt_origin_stamp_ns']==a['stamp_ns'] for a,b in zip(steps,steps[1:])))
        pid_err=[];pose_err=[];state_ok=True;turning=False;ls=(0.,0.,None);ang=(0.,0.,None);prev_settle=False;reasons=Counter();channel_max={'linear':{'i':0.,'d':0.},'angular':{'i':0.,'d':0.}}
        for r in steps:
            sx,sy,sa,_,_=states[r['stamp_ns']];pose=r['odom'];rho=math.hypot(cfg['target_odom_xy'][0]-sx,cfg['target_odom_xy'][1]-sy);alpha=wrap(math.atan2(cfg['target_odom_xy'][1]-sy,cfg['target_odom_xy'][0]-sx)-sa)
            pose_err.extend([abs(rho-r['rho']),abs(wrap(alpha-r['alpha'])),abs(sx-pose['x']),abs(sy-pose['y']),abs(wrap(sa-pose['yaw']))])
            if r['state']=='SETTLING':
                state_ok &= rho<=cfg['rho_tolerance_m'] and r['linear'] is None and r['angular'] is None and r['v']==r['w']==0.
                ls=ang=(0.,0.,None);prev_settle=True;continue
            if prev_settle:ls=ang=(0.,0.,None);prev_settle=False
            if turning:
                if abs(alpha)<cfg['turn_release_rad']:turning=False
            elif abs(alpha)>cfg['turn_enter_rad']:turning=True
            state_ok &= r['state']==('ALIGN' if turning else 'APPROACH')
            le,ls=pid_expected(r['rho'],r['dt'],cfg['pid_linear'],ls,False,not turning)
            ae,ang=pid_expected(r['alpha'],r['dt'],cfg['pid_angular'],ang,True,True)
            for channel,expect in [('linear',le),('angular',ae)]:
                actual=r[channel]
                pid_err.extend(nested_error(v,actual[k]) for k,v in expect.items())
                reasons[channel+':'+actual['antiwindup']]+=1
                for term in ['i','d']:
                    channel_max[channel][term]=max(channel_max[channel][term],abs(actual[term]));pid_activity[channel][term]=max(pid_activity[channel][term],abs(actual[term]))
            pid_err.extend([abs(le['output']-r['v']),abs(ae['output']-r['w'])])
        check(prefix+'errors_pose_recomputed',max(pose_err)<=TOL)
        check(prefix+'pid_all_terms_filter_antiwindup_recomputed',max(pid_err)<=TOL,{'max_error':max(pid_err)})
        check(prefix+'gate_and_settle_states_recomputed',state_ok)
        pid_commands={r['odom_stamp_ns']:r for r in commands if r['reason']=='pid_new_odom'}
        check(prefix+'pid_output_matches_published_commands',all(r['stamp_ns'] in pid_commands and r['v']==pid_commands[r['stamp_ns']]['v'] and r['w']==pid_commands[r['stamp_ns']]['w'] for r in steps if r['state']!='SETTLING'))
        check(prefix+'commands_bounded_and_finite',all(math.isfinite(r['v']) and math.isfinite(r['w']) and 0<=r['v']<=cfg['pid_linear']['output_max'] and abs(r['w'])<=cfg['pid_angular']['output_max'] for r in commands))
        maxwheel=max(max(abs(r['wheel_left_rad_s']),abs(r['wheel_right_rad_s'])) for r in truth)
        check(prefix+'applied_wheel_rates_within_model_limits',maxwheel<=wheel_limit,{'max_observed_rad_s':maxwheel,'model_limit_rad_s':wheel_limit})
        applied_err=max(max(abs(r['wheel_left_rad_s']-(r['applied_v']-.5*nominal*r['applied_w'])/radius),abs(r['wheel_right_rad_s']-(r['applied_v']+.5*nominal*r['applied_w'])/radius)) for r in truth)
        check(prefix+'applied_twist_wheel_conversion',applied_err<=TOL)
        ox,oy=origin['truth_world_position'][:2];oa=origin['truth_world_yaw'];c,s=math.cos(oa),math.sin(oa)
        def align(r):
            dx,dy=r['x']-ox,r['y']-oy;return (c*dx+s*dy,-s*dx+c*dy)
        xy=[align(r) for r in truth];errors=[math.dist(p,cfg['target_odom_xy']) for p in xy]
        drift=[math.hypot(p[0]-states[r['stamp_ns']][0],p[1]-states[r['stamp_ns']][1]) for p,r in zip(xy,truth)]
        path=sum(math.dist(a,b) for a,b in zip(xy,xy[1:]));maxstep=max(math.dist(a,b) for a,b in zip(xy,xy[1:]))
        check(prefix+'actual_motion_without_teleport',path>.05 and maxstep<.02,{'path_m':path,'max_step_m':maxstep})
        terminal=next(r for r in events if r['event']=='terminal');terminal_commands=[r for r in commands if r['monotonic']>=terminal['monotonic']]
        check(prefix+'terminal_commands_zero',len(terminal_commands)>0 and all(r['v']==r['w']==0 for r in terminal_commands))
        stop=[r for r in truth if r['t_sim']>=truth[-1]['t_sim']-.5]
        stop_v=max(math.hypot(r['velocity_world'][0],r['velocity_world'][1]) for r in stop);stop_w=max(abs(r['velocity_world'][5]) for r in stop)
        check(prefix+'terminal_hold_duration',controller['finished_clock']-controller['terminal_clock']>=1.)
        check(prefix+'final_physical_stop',stop_v<.005 and stop_w<.005 and all(r['applied_v']==r['applied_w']==0 for r in stop))
        after_terminal=[r for r in truth if r['t_sim']>=terminal['clock_sim_s']]
        first_applied_zero=next(r for r in after_terminal if r['applied_v']==r['applied_w']==0.)
        stable=None
        for candidate in after_terminal:
            window=[r for r in after_terminal if candidate['stamp_ns']<=r['stamp_ns']<=candidate['stamp_ns']+500_000_000]
            if window[-1]['stamp_ns']-window[0]['stamp_ns']>=500_000_000 and all(math.hypot(r['velocity_world'][0],r['velocity_world'][1])<.005 and abs(r['velocity_world'][5])<.005 for r in window):
                stable=candidate;break
        check(prefix+'physical_stop_stable_window_observed',stable is not None)
        post_xy=[align(r) for r in after_terminal]
        stop_detail={'reference':'last /clock received in terminal event; not exact simulator time of wall event',
                     'terminal_clock_received_s':terminal['clock_sim_s'],'first_applied_zero_sim_s':first_applied_zero['t_sim'],
                     'received_clock_to_first_applied_zero_s':first_applied_zero['t_sim']-terminal['clock_sim_s'],
                     'first_stable_half_second_sim_s':stable['t_sim'] if stable else None,
                     'received_clock_to_stable_window_s':stable['t_sim']-terminal['clock_sim_s'] if stable else None,
                     'truth_path_after_received_terminal_clock_m':sum(math.dist(a,b) for a,b in zip(post_xy,post_xy[1:])),
                     'truth_net_displacement_after_received_terminal_clock_m':math.dist(post_xy[0],post_xy[-1]),'sampling_period_s':.02}
        final_odom=states[truth[-1]['stamp_ns']];final_odom_error=math.dist(final_odom[:2],cfg['target_odom_xy'])
        settling=[r for r in steps if r['state']=='SETTLING'];settling_duration=settling[-1]['t_sim']-settling[0]['t_sim'] if settling else 0.
        terminal_latency=terminal_commands[0]['monotonic']-terminal['monotonic'];failure_metrics={}
        if cfg['expected_terminal']=='ARRIVED':
            check(prefix+'sustained_odom_arrival',settling_duration>=cfg['settle_s'] and final_odom_error<=cfg['rho_tolerance_m'] and all(r['rho']<=cfg['rho_tolerance_m'] for r in settling))
            check(prefix+'truth_diagnostic_arrival',errors[-1]<=cfg['truth_diagnostic_tolerance_m'],{'final_truth_error_m':errors[-1]})
        elif name=='odom_loss':
            injection=next(r for r in events if r['event']=='injected_odom_loss');drops=[r for r in odom if r['acceptance_reason']=='injected_drop']
            last=max((r for r in odom if r['accepted_for_control']),key=lambda r:r['received_monotonic'])
            age=terminal['monotonic']-last['received_monotonic'];sim_age=terminal['clock_sim_s']-stamp(last['header']['stamp'])/1e9
            check(prefix+'loss_injected_and_publisher_retained',len(drops)>0 and controller['loss_injected'] and max(stamp(r['header']['stamp']) for r in odom)>injection['received_stamp_ns'])
            check(prefix+'stale_condition_observed',age>=cfg['odom_stale_wall_s'] or sim_age>=cfg['odom_stale_sim_s'])
            check(prefix+'failure_did_not_claim_arrival',controller['terminal']=='ODOM_STALE' and not settling)
            check(prefix+'watchdog_trigger_consistent',terminal['trigger']['clock']=='monotonic_wall' and terminal['trigger']['age_s']>=cfg['odom_stale_wall_s'] or terminal['trigger']['clock']=='webots_simulation' and terminal['trigger']['age_s']>=cfg['odom_stale_sim_s'])
            failure_metrics={'injected_clock_s':injection['clock_sim_s'],'last_accepted_sim_s':stamp(last['header']['stamp'])/1e9,'wall_age_at_terminal_s':age,'sim_age_at_terminal_s':sim_age,'injection_to_terminal_wall_s':terminal['monotonic']-injection['monotonic'],'watchdog_trigger':terminal['trigger'],'last_accepted_odom_to_zero_command_wall_s':terminal_commands[0]['monotonic']-last['received_monotonic']}
        else:
            first_input=stamp(odom[0]['header']['stamp']);elapsed=terminal['clock_sim_s']-first_input/1e9
            check(prefix+'timeout_at_prespecified_deadline',elapsed>=cfg['sim_timeout_s'] and elapsed<=cfg['sim_timeout_s']+.2)
            check(prefix+'timeout_did_not_claim_arrival',controller['terminal']=='TIMEOUT' and not settling and final_odom_error>cfg['rho_tolerance_m'])
            failure_metrics={'elapsed_sim_at_timeout_s':elapsed}
        counts[name]={'native_encoder':len(enc),'native_truth':len(truth),'odom_received':len(odom),'odom_accepted':len(accepted),'ros_encoder':len(enc_ros),'ros_truth':len(truth_ros),'clock':len(clocks),'dynamic_tf':len(tf),'static_tf':len(static),'pid_steps':len(steps),'settling_steps':len(settling),'commands':len(commands),'events':len(events)}
        metrics[name]={'terminal':controller['terminal'],'target_odom_xy':cfg['target_odom_xy'],'final_odom_xy':list(final_odom[:2]),'final_truth_xy_aligned':xy[-1],'final_odom_error_m':final_odom_error,'final_truth_error_m':errors[-1],'truth_path_m':path,'truth_net_displacement_m':math.dist(xy[0],xy[-1]),'encoder_truth_drift_m':stats(drift),'max_encoder_arc_error':max(integration),'max_odom_error':max(odom_errors),'max_pid_recalculation_error':max(pid_err),'max_pose_error_recalculation':max(pose_err),'settling_duration_s':settling_duration,'first_pid_sim_s':steps[0]['t_sim'],'terminal_sim_s':terminal['clock_sim_s'],'terminal_command_latency_wall_s':terminal_latency,'final_half_second_max_xy_speed_m_s':stop_v,'final_half_second_max_yaw_speed_rad_s':stop_w,'max_wheel_rate_rad_s':maxwheel,'pid_term_activity':channel_max,'antiwindup_counts':dict(reasons),'failure':failure_metrics,'stop_dynamics':stop_detail,'ros_encoder_capture_boundaries':ros_capture_gaps}
        source_files=['scenario.json','scenario.wbt','execution.json','geometry.json','robot.urdf','odom_origin.json','odometry_config.json','controller_summary.json','encoders_native.jsonl','truth_native.jsonl','encoders_ros.jsonl','truth_ros.jsonl','odom.jsonl','clock.jsonl','tf.jsonl','tf_static.jsonl','commands.jsonl','pid_steps.jsonl','events.jsonl','driver_errors.jsonl']
        for n in source_files:
            p=folder/n;hashes[p.relative_to(ROOT).as_posix()]=sha(p)
        for p in (folder/'scripts').glob('*.py'):hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    check('same_controller_and_driver_all_scenarios',len(controller_hashes)==len(driver_hashes)==1)
    check('integral_derivative_effectively_nonzero_both_channels',all(v>1e-8 for ch in pid_activity.values() for v in ch.values()),pid_activity)
    plots=read(ROOT/'plot_manifest.json')
    check('plot_sources_hashes_match_audited_capture',all(sha(ROOT/p)==h for p,h in plots['sources_sha256'].items()))
    check('plot_outputs_hashes_match_manifest',all(sha(ROOT/r['path'])==r['sha256'] for r in plots['outputs']))
    for r in plots['outputs']:hashes[r['path']]=sha(ROOT/r['path'])
    for name in ['plot_manifest.json','plot_pid.py']:hashes[name]=sha(ROOT/name)
    for a in asset_manifest:hashes[a['path']]=sha(ROOT/a['path'])
    for p in (ROOT/'fontes').iterdir():hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    for name in ['assets/manifest.json','assets/ros2control_source.yml','assets/odometry_parameter_source.json','resultados/selected_runs.json','resultados/predeclared_protocol.json']:
        hashes[name]=sha(ROOT/name)
    report={'all_passed':all(r['passed'] for r in checks),'check_count':len(checks),'failed_count':sum(not r['passed'] for r in checks),'checks':checks,'selected_runs':selected,'counts':counts,'metrics':metrics,'pid_activity':pid_activity,'source_sha256':hashes,'tolerance_same_data':TOL,'method':'Independent stdlib midpoint/sinc encoder integration, alternate derivative-filter recurrence, all PID rows; no executor imports or simulation.','limitations':['Five deterministic simulations in an obstacle-free world, no proof of universal stability or optimal tuning.','Goal is XY position; final heading is unspecified.','Ground truth is evaluation only; encoder odometry can drift.','A zero command and physical standstill have different times.','Loss is injected by ignoring odometry at the controller while preserving publisher and raw records.','Corrupt NaN messages were not tested: strict JSON logging precedes finish(INVALID_ODOM), so serialization may raise first. The finally block attempts zero and the driver has its own watchdog, but this chain is not validated by these five runs.']}
    (ROOT/'AUDITORIA_INDEPENDENTE.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
    print(json.dumps({'all_passed':report['all_passed'],'check_count':len(checks),'failed':[r for r in checks if not r['passed']],'counts':counts,'metrics':metrics},indent=2))
    return 0 if report['all_passed'] else 1

if __name__=='__main__':raise SystemExit(main())
