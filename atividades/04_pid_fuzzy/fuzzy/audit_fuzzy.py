#!/usr/bin/env python3
"""Read-only independent Fuzzy experiment audit; stdlib, no executor imports or simulation."""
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
def membership(x,spec):
    a,b,c,d=spec[1:] if spec[0]=='trap' else (spec[1],spec[2],spec[2],spec[3])
    if not a<=x<=d:return 0.
    left=1. if a==b else clamp((x-a)/(b-a),0.,1.)
    right=1. if c==d else clamp((d-x)/(d-c),0.,1.)
    return min(left,right)

def fuzzy_expected(error,dt,cfg,enabled,refinement=1):
    value=clamp(error,*cfg['input_universe']);mu={k:membership(value,s) for k,s in cfg['input_memberships'].items()}
    rules=[{'rule_index':i,'if':a,'then':b,'activation':mu[a]} for i,(a,b) in enumerate(cfg['rules'])]
    lo,hi=cfg['output_universe'];n=(cfg['output_grid_points']-1)*refinement+1
    grid=[lo+(hi-lo)*i/(n-1) for i in range(n)]
    heights=[max(min(mu[a],membership(x,cfg['output_memberships'][b])) for a,b in cfg['rules']) for x in grid]
    weights=[(grid[1]-grid[0])/2]+[(grid[i+1]-grid[i-1])/2 for i in range(1,n-1)]+[(grid[-1]-grid[-2])/2]
    area=math.fsum(w*y for w,y in zip(weights,heights));moment=math.fsum(w*x*y for w,x,y in zip(weights,grid,heights))
    centroid=moment/area
    return {'error':error,'dt':dt,'fuzzified_input':value,'input_clamped':value!=error,'memberships':mu,'rules':rules,
            'aggregate_area':area,'aggregate_first_moment':moment,'defuzzified_output':centroid,
            'output':clamp(centroid,lo,hi) if enabled else 0.,'gate_enabled':enabled,'grid_points':n}

def exact_centroid(error,cfg):
    value=clamp(error,*cfg['input_universe']);functions=[];knots=set(cfg['output_universe']);lo,hi=cfg['output_universe']
    for antecedent,consequent in cfg['rules']:
        height=membership(value,cfg['input_memberships'][antecedent]);spec=cfg['output_memberships'][consequent]
        if not height:continue
        functions.append((height,spec))
        pts=sorted(set([lo,hi]+[float(x) for x in spec[1:] if lo<=x<=hi]))
        knots.update(pts)
        for x0,x1 in zip(pts,pts[1:]):
            y0,y1=membership(x0,spec),membership(x1,spec)
            if (y0-height)*(y1-height)<0:knots.add(x0+(height-y0)*(x1-x0)/(y1-y0))
    def f(x,pair):return min(pair[0],membership(x,pair[1]))
    first=sorted(knots)
    for x0,x1 in zip(first,first[1:]):
        for i,fa in enumerate(functions):
            for fb in functions[i+1:]:
                d0=f(x0,fa)-f(x0,fb);d1=f(x1,fa)-f(x1,fb)
                if d0*d1<0:knots.add(x0-d0*(x1-x0)/(d1-d0))
    points=sorted(knots);area=moment=0.
    for x0,x1 in zip(points,points[1:]):
        y0=max(f(x0,fa) for fa in functions);y1=max(f(x1,fa) for fa in functions)
        area+=(x1-x0)*(y0+y1)/2
        moment+=(x1-x0)*(x0*(2*y0+y1)+x1*(y0+2*y1))/6
    return moment/area

def compare_nested(a,b):
    if isinstance(a,dict):return max(compare_nested(v,b[k]) for k,v in a.items())
    if isinstance(a,list):return max([compare_nested(x,y) for x,y in zip(a,b)]+[0.]) if len(a)==len(b) else math.inf
    return nested_error(a,b)

def main():
    selected=read(ROOT/'resultados/selected_runs.json');protocol=read(ROOT/'resultados/predeclared_protocol.json')
    checks=[];metrics={};hashes={};counts={};rule_activity={'linear':Counter(),'angular':Counter()};quadrature_error={'linear':[],'angular':[]};comparison={}
    def check(name,ok,detail=None):
        row={'name':name,'passed':bool(ok)}
        if detail is not None:row['detail']=detail
        checks.append(row)
    check('six_prespecified_scenarios',set(selected)==set(protocol['scenarios'])=={'straight','diagonal','behind','odom_loss','short_timeout','nan_input'})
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
        commands=lines(folder/'commands.jsonl');steps=lines(folder/'fuzzy_steps.jsonl');events=lines(folder/'events.jsonl')
        prefix=name+': '
        expected_cfg={**protocol['base'],**protocol['scenarios'][name]}
        check(prefix+'configuration_matches_predeclared',all(cfg[k]==v for k,v in expected_cfg.items()))
        check(prefix+'protocol_declared_before_execution',datetime.datetime.fromisoformat(protocol['declared_utc'])<=datetime.datetime.fromisoformat(execution['started_utc']))
        check(prefix+'successful_process_and_expected_terminal',execution['result_code']==0 and controller['terminal']==cfg['expected_terminal'])
        check(prefix+'executed_snapshot_hashes',all(sha(folder/'scripts'/n)==h for n,h in execution['snapshot_hashes'].items()))
        check(prefix+'world_and_scenario_hashes',sha(folder/'scenario.wbt')==execution['world_sha256'] and sha(folder/'scenario.json')==execution['scenario_sha256'])
        controller_hashes.add(sha(folder/'scripts/fuzzy_controller.py'));driver_hashes.add(sha(folder/'scripts/fuzzy_odom_driver.py'))
        world=(folder/'scenario.wbt').read_text()
        check(prefix+'world_free_and_native_motion',geometry['obstacles']==[] and geometry['floor_size']==[14,14] and 'translation 0 0 0' in world and 'setSFVec3f' not in (folder/'scripts/fuzzy_odom_driver.py').read_text())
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
        check(prefix+'fuzzy_uses_accepted_odom_and_clock',all(r['stamp_ns'] in accepted and r['stamp_ns'] in clockset for r in steps) and len({r['stamp_ns'] for r in steps})==len(steps))
        check(prefix+'valid_control_dt',all(0<r['dt']<=cfg['max_control_dt_s'] and r['dt_origin_stamp_ns'] in accepted and abs((r['stamp_ns']-r['dt_origin_stamp_ns'])/1e9-r['dt'])<=TOL for r in steps) and all(b['dt_origin_stamp_ns']==a['stamp_ns'] for a,b in zip(steps,steps[1:])))
        fuzzy_err=[];pose_err=[];state_ok=True;turning=False;channel_quadrature={'linear':[],'angular':[]};observed_rules={'linear':Counter(),'angular':Counter()}
        for r in steps:
            sx,sy,sa,_,_=states[r['stamp_ns']];pose=r['odom'];rho=math.hypot(cfg['target_odom_xy'][0]-sx,cfg['target_odom_xy'][1]-sy);alpha=wrap(math.atan2(cfg['target_odom_xy'][1]-sy,cfg['target_odom_xy'][0]-sx)-sa)
            pose_err.extend([abs(rho-r['rho']),abs(wrap(alpha-r['alpha'])),abs(sx-pose['x']),abs(sy-pose['y']),abs(wrap(sa-pose['yaw']))])
            if r['state']=='SETTLING':
                state_ok &= rho<=cfg['rho_tolerance_m'] and r['linear'] is None and r['angular'] is None and r['v']==r['w']==0.
                continue
            if turning:
                if abs(alpha)<cfg['turn_release_rad']:turning=False
            elif abs(alpha)>cfg['turn_enter_rad']:turning=True
            state_ok &= r['state']==('ALIGN' if turning else 'APPROACH')
            le=fuzzy_expected(r['rho'],r['dt'],cfg['fuzzy_linear'],not turning)
            ae=fuzzy_expected(r['alpha'],r['dt'],cfg['fuzzy_angular'],True)
            for channel,expect in [('linear',le),('angular',ae)]:
                actual=r[channel];fuzzy_err.append(compare_nested(expect,actual))
                for rule in actual['rules']:
                    if rule['activation']>0:observed_rules[channel][rule['if']]+=1;rule_activity[channel][rule['if']]+=1
                err=abs(expect['defuzzified_output']-exact_centroid(expect['error'],cfg['fuzzy_'+channel]))
                channel_quadrature[channel].append(err);quadrature_error[channel].append(err)
            fuzzy_err.extend([abs(le['output']-r['v']),abs(ae['output']-r['w'])])
        check(prefix+'errors_pose_recomputed',max(pose_err)<=TOL)
        check(prefix+'fuzzy_memberships_all_rules_area_moment_output_recomputed',max(fuzzy_err)<=TOL,{'max_error':max(fuzzy_err)})
        check(prefix+'gate_and_settle_states_recomputed',state_ok)
        fuzzy_commands={r['odom_stamp_ns']:r for r in commands if r['reason']=='fuzzy_new_odom'}
        check(prefix+'fuzzy_output_matches_published_commands',all(r['stamp_ns'] in fuzzy_commands and r['v']==fuzzy_commands[r['stamp_ns']]['v'] and r['w']==fuzzy_commands[r['stamp_ns']]['w'] for r in steps if r['state']!='SETTLING'))
        check(prefix+'commands_bounded_and_finite',all(math.isfinite(r['v']) and math.isfinite(r['w']) and 0<=r['v']<=cfg['fuzzy_linear']['output_universe'][1] and abs(r['w'])<=cfg['fuzzy_angular']['output_universe'][1] for r in commands))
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
        stop=[r for r in truth if r['stamp_ns']>=truth[-1]['stamp_ns']-500_000_000]
        stop_v=max(math.hypot(r['velocity_world'][0],r['velocity_world'][1]) for r in stop);stop_w=max(abs(r['velocity_world'][5]) for r in stop)
        check(prefix+'terminal_hold_duration',controller['finished_clock']-controller['terminal_clock']>=1.)
        check(prefix+'final_physical_stop',stop_v<.005 and stop_w<.005 and all(r['applied_v']==r['applied_w']==0 for r in stop))
        terminal_clock_ns=round(terminal['clock_sim_s']*1e9)
        after_terminal=[r for r in truth if r['stamp_ns']>=terminal_clock_ns]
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
                     'received_clock_to_first_applied_zero_s':(first_applied_zero['stamp_ns']-terminal_clock_ns)/1e9,
                     'first_stable_half_second_sim_s':stable['t_sim'] if stable else None,
                     'received_clock_to_stable_window_s':(stable['stamp_ns']-terminal_clock_ns)/1e9 if stable else None,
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
            failure_metrics={'last_received_clock_at_injection_s':injection['clock_sim_s'],'injected_message_stamp_ns':injection['received_stamp_ns'],'injected_message_sim_s':injection['received_stamp_ns']/1e9,'last_accepted_sim_s':stamp(last['header']['stamp'])/1e9,'wall_age_at_terminal_s':age,'sim_age_at_terminal_s':sim_age,'injection_to_terminal_wall_s':terminal['monotonic']-injection['monotonic'],'watchdog_trigger':terminal['trigger'],'last_accepted_odom_to_zero_command_wall_s':terminal_commands[0]['monotonic']-last['received_monotonic']}
        elif name=='short_timeout':
            first_input=stamp(odom[0]['header']['stamp']);elapsed=terminal['clock_sim_s']-first_input/1e9
            check(prefix+'timeout_at_prespecified_deadline',elapsed>=cfg['sim_timeout_s'] and elapsed<=cfg['sim_timeout_s']+.2)
            check(prefix+'timeout_did_not_claim_arrival',controller['terminal']=='TIMEOUT' and not settling and final_odom_error>cfg['rho_tolerance_m'])
            failure_metrics={'elapsed_sim_at_timeout_s':elapsed}
        else:
            bad=[r for r in odom if r['acceptance_reason']=='nonfinite'];injected=[r for r in events if r['event']=='injected_nan']
            check(prefix+'nan_injected_logged_and_rejected',len(bad)==len(injected)==1 and bad[0]['control_input']['x']=='NaN' and not bad[0]['accepted_for_control'])
            check(prefix+'nan_terminal_controlled',controller['terminal']=='INVALID_ODOM' and terminal['trigger']['validation_reason']=='nonfinite' and not settling)
            failure_metrics={'last_received_clock_at_nan_injection_s':injected[0]['clock_sim_s'],'injected_message_stamp_ns':injected[0]['received_stamp_ns'],'nan_control_x':injected[0]['injected_control_x'],'original_ros_x':bad[0]['pose']['pose']['position']['x'],'nan_injection_to_terminal_wall_s':terminal['monotonic']-injected[0]['monotonic'],'nan_injection_to_zero_command_wall_s':terminal_commands[0]['monotonic']-injected[0]['monotonic']}
        counts[name]={'native_encoder':len(enc),'native_truth':len(truth),'odom_received':len(odom),'odom_accepted':len(accepted),'ros_encoder':len(enc_ros),'ros_truth':len(truth_ros),'clock':len(clocks),'dynamic_tf':len(tf),'static_tf':len(static),'fuzzy_steps':len(steps),'settling_steps':len(settling),'commands':len(commands),'events':len(events)}
        metrics[name]={'terminal':controller['terminal'],'target_odom_xy':cfg['target_odom_xy'],'final_odom_xy':list(final_odom[:2]),'final_truth_xy_aligned':xy[-1],'final_odom_error_m':final_odom_error,'final_truth_error_m':errors[-1],'truth_path_m':path,'truth_net_displacement_m':math.dist(xy[0],xy[-1]),'encoder_truth_drift_m':stats(drift),'max_encoder_arc_error':max(integration),'max_odom_error':max(odom_errors),'max_fuzzy_recalculation_error':max(fuzzy_err),'max_pose_error_recalculation':max(pose_err),'settling_duration_s':settling_duration,'first_fuzzy_sim_s':steps[0]['t_sim'],'terminal_sim_s':terminal['clock_sim_s'],'terminal_command_latency_wall_s':terminal_latency,'final_half_second_max_xy_speed_m_s':stop_v,'final_half_second_max_yaw_speed_rad_s':stop_w,'max_wheel_rate_rad_s':maxwheel,'rule_activation_counts':{k:dict(v) for k,v in observed_rules.items()},'centroid_quadrature_error_vs_exact':{k:stats(v) for k,v in channel_quadrature.items()},'failure':failure_metrics,'stop_dynamics':stop_detail,'ros_encoder_capture_boundaries':ros_capture_gaps}
        metrics[name]['truth_yaw_travel_rad']=sum(abs(wrap(b['yaw']-a['yaw'])) for a,b in zip(truth,truth[1:]))
        source_files=['scenario.json','scenario.wbt','execution.json','geometry.json','robot.urdf','odom_origin.json','odometry_config.json','controller_summary.json','encoders_native.jsonl','truth_native.jsonl','encoders_ros.jsonl','truth_ros.jsonl','odom.jsonl','clock.jsonl','tf.jsonl','tf_static.jsonl','commands.jsonl','fuzzy_steps.jsonl','events.jsonl','driver_errors.jsonl']
        for n in source_files:
            p=folder/n;hashes[p.relative_to(ROOT).as_posix()]=sha(p)
        for p in (folder/'scripts').glob('*.py'):hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    check('same_controller_and_driver_all_scenarios',len(controller_hashes)==len(driver_hashes)==1)
    inference_checks={}
    for channel in ['linear','angular']:
        config=protocol['base']['fuzzy_'+channel];lo,hi=config['input_universe']
        points=sorted(set([lo+(hi-lo)*i/1000 for i in range(1001)]+[float(v) for spec in config['input_memberships'].values() for v in spec[1:]]))
        outputs=[fuzzy_expected(x,.02,config,True) for x in points]
        check(channel+': continuous_partition_knots_covered',all(max(r['memberships'].values())>0 and r['aggregate_area']>0 for r in outputs))
        check(channel+': membership_and_output_bounds',all(all(0<=m<=1 for m in r['memberships'].values()) and config['output_universe'][0]<=r['output']<=config['output_universe'][1] for r in outputs))
        check(channel+': all_declared_rules_activated_on_test_grid',all(any(r['rules'][i]['activation']>0 for r in outputs) for i in range(len(config['rules']))))
        check(channel+': input_clipping_preserves_endpoint_response',abs(fuzzy_expected(lo-100,.02,config,True)['output']-outputs[0]['output'])<TOL and abs(fuzzy_expected(hi+100,.02,config,True)['output']-outputs[-1]['output'])<TOL)
        coarse_errors=[abs(r['output']-exact_centroid(x,config)) for x,r in zip(points,outputs)]
        # A denser deterministic sample checks quadrature sensitivity without running a robot.
        refinement_points=sorted(set([lo+(hi-lo)*i/100 for i in range(101)]+[float(v) for spec in config['input_memberships'].values() for v in spec[1:]]))
        refinement_error=[abs(fuzzy_expected(x,.02,config,True,4)['output']-exact_centroid(x,config)) for x in refinement_points]
        check(channel+': refined_quadrature_error_small',max(refinement_error)<1e-5,{'max_abs_difference_from_exact':max(refinement_error)})
        observed=set(rule_activity[channel]);all_rules=set(config['input_memberships'])
        inference_checks[channel]={'domain_samples':len(points),'coverage_min_max_membership':min(max(r['memberships'].values()) for r in outputs),
            'output_min':min(r['output'] for r in outputs),'output_max':max(r['output'] for r in outputs),
            'coarse_grid_error_vs_exact_centroid':stats(coarse_errors),'refined_grid_factor':4,'refined_input_samples':len(refinement_points),
            'refined_error_vs_exact_centroid':stats(refinement_error),'observed_rule_labels':sorted(observed),'unobserved_rule_labels':sorted(all_rules-observed)}
        if channel=='angular':
            symmetry=max(abs(r['output']+fuzzy_expected(-x,.02,config,True)['output']) for x,r in zip(points,outputs))
            check('angular: sign_and_zero',all(x*r['output']>=-1e-14 for x,r in zip(points,outputs)) and abs(fuzzy_expected(0,.02,config,True)['output'])<TOL)
            check('angular: odd_symmetry',symmetry<TOL,{'max_symmetry_error':symmetry})
            inference_checks[channel]['max_symmetry_error']=symmetry
        else:check('linear: monotone_sampled_response',all(b['output']>=a['output']-1e-12 for a,b in zip(outputs,outputs[1:])))

    baseline=ROOT/'baseline_pid';baseline_manifest=read(baseline/'source_manifest.json');baseline_selection=read(baseline/'resultados/selected_runs.json')
    baseline_audit=read(baseline/'registro_original/AUDITORIA_INDEPENDENTE.json')
    check('baseline_copies_have_original_hashes',all(sha(baseline/r['copy_relative'])==r['sha256'] for r in baseline_manifest['files']))
    check('baseline_was_approved_and_raw_match_audit',baseline_audit['all_passed'] and all(baseline_audit['source_sha256'].get(r['source_relative'],r['sha256'])==r['sha256'] for r in baseline_manifest['files']))
    check('same_official_model_assets_as_baseline',all(baseline_audit['source_sha256'][a['path']]==sha(ROOT/a['path']) for a in asset_manifest))
    common=['rho_tolerance_m','truth_diagnostic_tolerance_m','settle_s','terminal_hold_s','warmup_s','odom_stale_wall_s','odom_stale_sim_s','max_control_dt_s','sim_timeout_s','wall_timeout_s','turn_enter_rad','turn_release_rad','seed','target_odom_xy','target_frame']
    comparison_rows=[]
    for name,relative in baseline_selection.items():
        folder=baseline/relative;bcfg=read(folder/'scenario.json');fcfg=read(ROOT/selected[name]/'scenario.json')
        borigin=read(folder/'odom_origin.json');benc=lines(folder/'encoders_native.jsonl');btruth=lines(folder/'truth_native.jsonl');bsteps=lines(folder/'pid_steps.jsonl');bevents=lines(folder/'events.jsonl')
        check(name+': comparison_common_conditions',all(bcfg[k]==fcfg[k] for k in common) and bcfg['pid_linear']['output_min']==fcfg['fuzzy_linear']['output_universe'][0] and bcfg['pid_linear']['output_max']==fcfg['fuzzy_linear']['output_universe'][1] and bcfg['pid_angular']['output_min']==fcfg['fuzzy_angular']['output_universe'][0] and bcfg['pid_angular']['output_max']==fcfg['fuzzy_angular']['output_universe'][1])
        check(name+': comparison_same_geometry_and_odometry',read(folder/'geometry.json')==read(ROOT/selected[name]/'geometry.json') and read(folder/'odometry_config.json')==read(ROOT/selected[name]/'odometry_config.json'))
        x=y=angle=0.;prev=None;max_recalc=0.
        for r in benc:
            if prev:
                dl=radius*(r['left_rad']-prev['left_rad']);dr=radius*(r['right_rad']-prev['right_rad']);ds=(dl+dr)/2;da=(dr-dl)/separation;half=da/2
                sinc=1-half*half/6+half**4/120 if abs(half)<1e-8 else math.sin(half)/half
                x+=ds*sinc*math.cos(angle+half);y+=ds*sinc*math.sin(angle+half);angle+=da
            max_recalc=max(max_recalc,abs(x-r['odom_x']),abs(y-r['odom_y']),abs(angle-r['odom_yaw']));prev=r
        check(name+': baseline_encoder_recalculation',max_recalc<TOL)
        ox,oy=borigin['truth_world_position'][:2];a=borigin['truth_world_yaw'];ca,sa=math.cos(a),math.sin(a)
        points=[(ca*(r['x']-ox)+sa*(r['y']-oy),-sa*(r['x']-ox)+ca*(r['y']-oy)) for r in btruth]
        bt=next(r for r in bevents if r['event']=='terminal')
        pmetrics={'control_to_terminal_s':bt['clock_sim_s']-bsteps[0]['t_sim'],'final_odom_error_m':math.hypot(x-bcfg['target_odom_xy'][0],y-bcfg['target_odom_xy'][1]),'final_truth_error_m':math.dist(points[-1],bcfg['target_odom_xy']),'truth_path_m':sum(math.dist(a,b) for a,b in zip(points,points[1:])),'truth_yaw_travel_rad':sum(abs(wrap(b['yaw']-a['yaw'])) for a,b in zip(btruth,btruth[1:]))}
        m=metrics[name];fmetrics={k:m[k] for k in ['final_odom_error_m','final_truth_error_m','truth_path_m','truth_yaw_travel_rad']};fmetrics['control_to_terminal_s']=m['terminal_sim_s']-m['first_fuzzy_sim_s']
        comparison_rows.append({'scenario':name,'target_odom_xy':bcfg['target_odom_xy'],'pid_run':relative,'fuzzy_run':selected[name],'pid':pmetrics,'fuzzy':fmetrics,'fuzzy_minus_pid':{k:fmetrics[k]-pmetrics[k] for k in pmetrics}})
    comparison={'scope':'Descriptive comparison of one selected arrival run per controller/scenario; no statistical superiority claim.',
                'timing_definition':'Last /clock received at terminal minus simulated stamp of first recorded PID/Fuzzy calculation; includes settling, excludes initial warmup.',
                'position_reference':'Truth XY aligned to first encoder origin; goal is XY without final heading.',
                'rows':comparison_rows,'baseline_manifest_sha256':sha(baseline/'source_manifest.json')}
    (ROOT/'resultados/comparacao_pid_fuzzy.json').write_text(json.dumps(comparison,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf8')
    hashes['resultados/comparacao_pid_fuzzy.json']=sha(ROOT/'resultados/comparacao_pid_fuzzy.json')
    for r in baseline_manifest['files']:
        p=baseline/r['copy_relative'];hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    for p in [baseline/'source_manifest.json',baseline/'resultados/selected_runs.json']:hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    plots=read(ROOT/'plot_manifest.json')
    check('plot_sources_hashes_match_audited_capture',all(sha(ROOT/p)==h for p,h in plots['sources_sha256'].items()))
    check('plot_outputs_hashes_match_manifest',all(sha(ROOT/r['path'])==r['sha256'] for r in plots['outputs']))
    for r in plots['outputs']:hashes[r['path']]=sha(ROOT/r['path'])
    for name in ['plot_manifest.json','plot_fuzzy.py']:hashes[name]=sha(ROOT/name)
    for a in asset_manifest:hashes[a['path']]=sha(ROOT/a['path'])
    for p in (ROOT/'fontes').iterdir():hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    for name in ['assets/manifest.json','assets/ros2control_source.yml','assets/odometry_parameter_source.json','resultados/selected_runs.json','resultados/predeclared_protocol.json']:
        hashes[name]=sha(ROOT/name)
    report={'all_passed':all(r['passed'] for r in checks),'check_count':len(checks),'failed_count':sum(not r['passed'] for r in checks),'checks':checks,'selected_runs':selected,'counts':counts,'metrics':metrics,'rule_activation_counts':{k:dict(v) for k,v in rule_activity.items()},'centroid_quadrature_error_vs_exact':{k:stats(v) for k,v in quadrature_error.items()},'inference_contract':inference_checks,'comparison_pid_fuzzy':comparison,'source_sha256':hashes,'tolerance_same_data':TOL,'method':'Independent stdlib midpoint/sinc encoder integration, independent node-weight quadrature, analytical piecewise-linear centroid, all Fuzzy rules and outputs; no executor imports or simulation.','limitations':['Six deterministic simulations in an obstacle-free world, including one separate NaN regression; no proof of universal stability or optimal tuning.','Goal is XY position; final heading is unspecified.','Ground truth is evaluation only; encoder odometry can drift.','A zero command and physical standstill have different times.','Loss is injected by ignoring odometry at the controller while preserving publisher and raw records.','NaN was injected into a controller-local x copy; the original ROS message was preserved. This does not test every transport or malformed-message failure.']}
    (ROOT/'AUDITORIA_INDEPENDENTE.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
    print(json.dumps({'all_passed':report['all_passed'],'check_count':len(checks),'failed':[r for r in checks if not r['passed']],'counts':counts,'metrics':metrics},indent=2))
    return 0 if report['all_passed'] else 1

if __name__=='__main__':raise SystemExit(main())
