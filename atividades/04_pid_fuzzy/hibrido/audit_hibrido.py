#!/usr/bin/env python3
"""Read-only independent hybrid PID/Fuzzy experiment audit; stdlib, no executor imports or simulation."""
from pathlib import Path
from collections import Counter
import datetime,hashlib,json,math,re,struct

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

def compare(a,b):
    if isinstance(a,dict):return max([compare(v,b[k]) for k,v in a.items()]+[0.])
    if isinstance(a,list):return max([compare(x,y) for x,y in zip(a,b)]+[0.]) if len(a)==len(b) else math.inf
    return nested_error(a,b)

def membership(x,spec):
    a,b,c,d=spec[1:] if spec[0]=='trap' else (spec[1],spec[2],spec[2],spec[3])
    if not a<=x<=d:return 0.
    return min(1. if a==b else clamp((x-a)/(b-a),0.,1.),1. if c==d else clamp((d-x)/(d-c),0.,1.))

def fuzzy(front,side,model):
    if not math.isfinite(front) or not math.isfinite(side):raise ValueError('Nonfinite input')
    inputs={'front':clamp(front,.12,3.5),'side':clamp(side,.12,3.5)}
    mus={k:{name:membership(inputs[k],spec) for name,spec in terms.items()} for k,terms in model['input_memberships'].items()}
    output={'inputs':inputs,'memberships':mus};exact={}
    for channel in ['linear','angular']:
        cfg=model[channel];rules=[{'index':i,'activation':min(mus[v][term] for v,term in rule['if']),'consequent':rule['then']} for i,rule in enumerate(cfg['rules'])]
        lo,hi=cfg['universe'];n=cfg['grid_points'];grid=[lo+(hi-lo)*i/(n-1) for i in range(n)]
        functions=[(r['activation'],cfg['outputs'][r['consequent']]) for r in rules]
        def aggregate(x):return max(min(a,membership(x,s)) for a,s in functions)
        heights=[aggregate(x) for x in grid]
        weights=[(grid[1]-grid[0])/2]+[(grid[i+1]-grid[i-1])/2 for i in range(1,n-1)]+[(grid[-1]-grid[-2])/2]
        area=math.fsum(w*y for w,y in zip(weights,heights));moment=math.fsum(w*x*y for w,x,y in zip(weights,grid,heights))
        output[channel]={'rules':rules,'area':area,'first_moment':moment,'defuzzified':moment/area}
        knots={lo,hi}
        for height,spec in functions:
            points=sorted(set([lo,hi]+[float(x) for x in spec[1:] if lo<=x<=hi]));knots.update(points)
            for x0,x1 in zip(points,points[1:]):
                y0,y1=membership(x0,spec),membership(x1,spec)
                if (y0-height)*(y1-height)<0:knots.add(x0+(height-y0)*(x1-x0)/(y1-y0))
        initial=sorted(knots)
        def clipped(x,f):return min(f[0],membership(x,f[1]))
        for x0,x1 in zip(initial,initial[1:]):
            for i,fa in enumerate(functions):
                for fb in functions[i+1:]:
                    d0=clipped(x0,fa)-clipped(x0,fb);d1=clipped(x1,fa)-clipped(x1,fb)
                    if d0*d1<0:knots.add(x0-d0*(x1-x0)/(d1-d0))
        points=sorted(knots);areas=[];moments=[]
        for x0,x1 in zip(points,points[1:]):
            y0,y1=aggregate(x0),aggregate(x1);dx=x1-x0
            areas.append(dx*(y0+y1)/2);moments.append(dx*(x0*(2*y0+y1)+x1*(y0+2*y1))/6)
        exact[channel]=math.fsum(moments)/math.fsum(areas)
    return output,exact

def real(x):return float(x)
def f32(x):return struct.unpack('<f',struct.pack('<f',x))[0]
def scan_geometry(row):
    bins={k:[] for k in ['front','left','right']};expected=Counter();points=[];invalid=0
    for i,raw in enumerate(row['ranges']):
        r=real(raw);angle=wrap(row['angle_min']+i*row['angle_increment']);degrees=math.degrees(angle)
        keys=[k for k,a,b in [('front',-25,25),('left',60,120),('right',-120,-60)] if a<=degrees<=b]
        expected.update(keys)
        if math.isfinite(r) and row['range_min']<=r<=row['range_max']:
            distance=r;points.append((i,r*math.cos(angle)-.03,r*math.sin(angle)))
        elif r==math.inf:distance=row['range_max']
        else:invalid+=1;continue
        for k in keys:bins[k].append(distance)
    sectors={k:{'distance':min(v) if v else None,'valid_count':len(v),'expected_count':expected[k]} for k,v in bins.items()}
    return sectors,points,invalid

def corridor(points,rho,alpha,width,rmax):
    blocked=[];lateral_values=[];c,s=math.cos(alpha),math.sin(alpha)
    for i,x,y in points:
        along=x*c+y*s;lateral=-x*s+y*c
        if 0<along<rho:
            lateral_values.append(abs(lateral))
            if abs(lateral)<width:blocked.append(i)
    return {'clear':rho+.03<=rmax and not blocked,'range_covers_goal':rho+.03<=rmax,'half_width_m':width,'blocked_indices':blocked,'minimum_lateral_m':min(lateral_values) if lateral_values else None}

def box_distance(x,y,box):
    dx=abs(x-box['center'][0])-box['size'][0]/2;dy=abs(y-box['center'][1])-box['size'][1]/2
    return max(dx,dy) if dx<=0 and dy<=0 else math.hypot(max(dx,0),max(dy,0))

def main():
    selected=read(ROOT/'resultados/selected_runs.json');protocol=read(ROOT/'resultados/predeclared_protocol.json')
    checks=[];metrics={};counts={};hashes={};controller_hashes=set();driver_hashes=set();fuzzy_cache={}
    rule_activity={'linear':Counter(),'angular':Counter()};quad={'linear':[],'angular':[]};pid_activity={channel:{term:0. for term in ['p','i','d']} for channel in ['linear','angular']}
    def check(name,ok,detail=None):
        checks.append({'name':name,'passed':bool(ok),**({'detail':detail} if detail is not None else {})})
    check('six_predeclared_scenarios',set(selected)==set(protocol['scenarios'])=={'free','avoid_left','avoid_right','scan_loss','odom_loss','short_timeout'})
    assets=read(ROOT/'assets/manifest.json');check('official_assets_hashes',all(sha(ROOT/a['path'])==a['local_sha256'] for a in assets))
    body=read(ROOT/'fontes/GEOMETRIA_BURGER_REFERENCIA.json')
    check('reference_body_geometry_applies_to_same_PROTOs',all(sha(ROOT/r['file'])==r['sha256'] for r in body['inputs'].values()))
    bounds=[math.hypot(.032+.097/2,.137/2),math.hypot(.032+.135/2,.095/2),.08+math.hypot(.033,.018/2),.081+.004,abs(-.03+.014)+math.sqrt(.07**2+.01**2+.1**2)/2,.03+math.hypot(.032,.021/2),math.hypot(-.03+.035,.0245)+.02+math.hypot(.0015,.0025)]
    check('body_radial_bounds_recalculated',max(abs(a-b['radius_upper_bound_m']) for a,b in zip(bounds,body['components']))<TOL)
    yaml=(ROOT/'assets/ros2control_source.yml').read_text();calib=read(ROOT/'assets/odometry_parameter_source.json')
    check('calibration_source_hash',sha(ROOT/'assets/ros2control_source.yml')==calib['sha256'])
    calibration={k:float(re.search(r'^\s*'+k+r':\s*([\d.]+)',yaml,re.M).group(1)) for k in ['wheel_radius','wheel_separation','wheel_separation_multiplier']}
    radius=calibration['wheel_radius'];nominal=calibration['wheel_separation'];separation=nominal*calibration['wheel_separation_multiplier']
    check('official_calibration_values',calibration=={'wheel_radius':.033,'wheel_separation':.16,'wheel_separation_multiplier':1.112})
    proto=next((ROOT/'assets').rglob('TurtleBot3Burger.proto')).read_text();wheel_limit=min(float(x) for x in re.findall(r'maxVelocity\s+([\d.]+)',proto))
    for name,relative in selected.items():
        folder=ROOT/relative;folder.resolve().relative_to(ROOT.resolve());prefix=name+': '
        cfg=read(folder/'scenario.json');execution=read(folder/'execution.json');origin=read(folder/'odom_origin.json');sensor=read(folder/'sensor_config.json');geometry=read(folder/'geometry.json');controller=read(folder/'controller_summary.json')
        enc=lines(folder/'encoders_native.jsonl');truth=lines(folder/'truth_native.jsonl');odom=lines(folder/'odom.jsonl');scans=lines(folder/'scans.jsonl');acquisitions=lines(folder/'sensor_acquisitions.jsonl')
        enc_ros=lines(folder/'encoders_ros.jsonl');truth_ros=lines(folder/'truth_ros.jsonl');clocks=lines(folder/'clock.jsonl');commands=lines(folder/'commands.jsonl');steps=lines(folder/'hybrid_steps.jsonl');events=lines(folder/'events.jsonl')
        tf=[t for row in lines(folder/'tf.jsonl') for t in row['transforms']];static=[t for row in lines(folder/'tf_static.jsonl') for t in row['transforms']]
        check(prefix+'predeclared_configuration',all(cfg[k]==v for k,v in {**protocol['base'],**protocol['scenarios'][name]}.items()))
        check(prefix+'declaration_precedes_execution',datetime.datetime.fromisoformat(protocol['declared_utc'])<=datetime.datetime.fromisoformat(execution['started_utc']))
        check(prefix+'process_terminal',execution['result_code']==0 and controller['terminal']==cfg['expected_terminal'])
        check(prefix+'snapshot_and_world_hashes',all(sha(folder/'scripts'/n)==h for n,h in execution['snapshot_hashes'].items()) and sha(folder/'scenario.wbt')==execution['world_sha256'] and sha(folder/'scenario.json')==execution['scenario_sha256'])
        controller_hashes.add(sha(folder/'scripts/hybrid_controller.py'));driver_hashes.add(sha(folder/'scripts/hybrid_driver.py'))
        world=(folder/'scenario.wbt').read_text();driver=(folder/'scripts/hybrid_driver.py').read_text();control=(folder/'scripts/hybrid_controller.py').read_text()
        check(prefix+'native_model_geometry_matches_scenario',geometry['obstacles']==cfg['obstacles'] and 'supervisor TRUE' in world and 'RobotisLds01 { noise 0 }' in world and all(('name "'+b['name']+'"') in world and 'size '+' '.join(map(str,b['size'])) in world and 'translation '+' '.join(map(str,b['center'])) in world for b in cfg['obstacles']))
        check(prefix+'observed_sensors_no_teleport_or_truth_feedback',all(t not in driver for t in ['setSFVec3f','setSFRotation','resetPhysics']) and 'getRangeImage()' in driver and "self.enc_left.getValue()" in driver and "lambda m:self.log('truth_ros.jsonl'" in control and "['obstacles']" not in control)
        ei={r['stamp_ns']:r for r in enc};ti={r['stamp_ns']:r for r in truth};clockset={stamp(r['clock']) for r in clocks}
        check(prefix+'native_time_regular_unique',len(ei)==len(enc)==len(ti)==len(truth) and set(ei)==set(ti) and all(b['stamp_ns']-a['stamp_ns']==20_000_000 for a,b in zip(enc,enc[1:])))
        check(prefix+'origin_calibration_frames',origin['stamp_ns']==enc[0]['stamp_ns'] and origin['initial_encoder_left_rad']==enc[0]['left_rad'] and origin['initial_encoder_right_rad']==enc[0]['right_rad'] and origin['truth_world_position']==truth[0]['position'] and sensor['wheel_radius_m']==radius and sensor['wheel_separation_effective_m']==separation and all(r['header']['frame_id']=='odom' and r['child_frame_id']=='base_link' for r in odom))
        check(prefix+'ros_truth_encoder_match_native',all(r==ei[r['stamp_ns']] for r in enc_ros) and all(r==ti[r['stamp_ns']] for r in truth_ros))
        states={};x=y=angle=0.;previous=None;integration=[];deltas=[]
        for r in enc:
            ds=da=dt=dl=dr=0.
            if previous:
                dt=(r['stamp_ns']-previous['stamp_ns'])/1e9;dl=radius*(r['left_rad']-previous['left_rad']);dr=radius*(r['right_rad']-previous['right_rad']);ds=(dl+dr)/2;da=(dr-dl)/separation;h=da/2
                scale=1-h*h/6+h**4/120 if abs(h)<1e-8 else math.sin(h)/h;x+=ds*scale*math.cos(angle+h);y+=ds*scale*math.sin(angle+h);angle+=da
            states[r['stamp_ns']]=(x,y,angle,ds/dt if dt else 0.,da/dt if dt else 0.)
            integration.extend([abs(x-r['odom_x']),abs(y-r['odom_y']),abs(angle-r['odom_yaw'])]);deltas.extend(abs(v-r[k]) for k,v in [('dt_s',dt),('dl_m',dl),('dr_m',dr),('ds_m',ds),('dtheta_rad',da)]);previous=r
        check(prefix+'encoder_midpoint_sinc_recalculation',max(integration)<=TOL and max(deltas)<=TOL)
        odom_err=[];tf_err=[]
        for r in odom:
            sx,sy,sa,sv,sw=states[stamp(r['header']['stamp'])];p=r['pose']['pose']['position'];q=r['pose']['pose']['orientation'];tw=r['twist']['twist'];odom_err.extend([abs(p['x']-sx),abs(p['y']-sy),abs(q['z']-math.sin(sa/2)),abs(q['w']-math.cos(sa/2)),abs(tw['linear']['x']-sv),abs(tw['angular']['z']-sw)])
        for r in tf:
            sx,sy,sa,_,_=states[stamp(r['header']['stamp'])];p=r['transform']['translation'];q=r['transform']['rotation'];tf_err.extend([abs(p['x']-sx),abs(p['y']-sy),abs(q['z']-math.sin(sa/2)),abs(q['w']-math.cos(sa/2))])
        check(prefix+'ROS_odom_TF_recalculated',max(odom_err+tf_err)<=TOL and all(r['header']['frame_id']=='odom' and r['child_frame_id']=='base_link' for r in tf))
        check(prefix+'static_lidar_extrinsic',len(static)>=1 and all(r['header']['frame_id']=='base_link' and r['child_frame_id']=='lidar_link' and compare(r['transform'],{'translation':dict(x=-.03,y=0.,z=.173),'rotation':dict(x=0.,y=0.,z=0.,w=1.)})<=TOL for r in static))
        n=sensor['horizontal_resolution'];fov=sensor['field_of_view_rad'];inc=-fov/n;start=fov/2+inc/2
        check(prefix+'native_acquisition_phase_unique',len({r['stamp_ns'] for r in acquisitions})==len(acquisitions) and all(r['stamp_ns']==r['scheduled_acquisition_ns']==sensor['enable_sim_ns']+(i+1)*100_000_000 for i,r in enumerate(acquisitions)))
        acquisition_stamps={r['stamp_ns'] for r in acquisitions};scan_stamps={stamp(r['header']['stamp']) for r in scans}
        check(prefix+'scans_unique_from_real_acquisitions',len(scan_stamps)==len(scans) and scan_stamps<=acquisition_stamps)
        missing_scan_stamps=sorted(acquisition_stamps-scan_stamps)
        scan_capture_boundaries={'before_first_ROS_stamp':[s for s in missing_scan_stamps if s<min(scan_stamps)],'within_ROS_span':[s for s in missing_scan_stamps if min(scan_stamps)<=s<=max(scan_stamps)],'after_last_ROS_stamp':[s for s in missing_scan_stamps if s>max(scan_stamps)]}
        check(prefix+'no_internal_scan_capture_gap',not scan_capture_boundaries['within_ROS_span'])
        check(prefix+'metadata_native_fixed_snapshot',n==360 and sensor['sampling_period_ms']==100 and sensor['noise']==0 and all(r['header']['frame_id']=='lidar_link' and len(r['ranges'])==n and r['angle_min']==f32(start) and r['angle_increment']==f32(inc) and r['angle_max']==f32(start+(n-1)*inc) and r['range_min']==f32(sensor['range_min_m']) and r['range_max']==f32(sensor['range_max_m']) and r['time_increment']==0 and r['scan_time']==f32(.1) for r in scans))
        scan_data={};sector_err=[]
        for r in scans:
            sectors,points,invalid=scan_geometry(r);scan_data[r['scan_id']]=(r,sectors,points,invalid)
            if r['accepted_for_control']:sector_err.append(compare(sectors,r['sector_metrics']))
        check(prefix+'scan_sectors_recalculated',max(sector_err+[0.])<=TOL)
        accepted={stamp(r['header']['stamp']):r for r in odom if r['accepted_for_control']}
        check(prefix+'steps_accepted_inputs_unique_and_dt',len({r['stamp_ns'] for r in steps})==len(steps) and all(r['stamp_ns'] in accepted and r['stamp_ns'] in clockset and r['dt_origin_stamp_ns'] in accepted and 0<r['dt']<=cfg['max_control_dt_s'] and abs((r['stamp_ns']-r['dt_origin_stamp_ns'])/1e9-r['dt'])<TOL and scan_data[r['scan_id']][0]['accepted_for_control'] for r in steps) and all(b['dt_origin_stamp_ns']==a['stamp_ns'] for a,b in zip(steps,steps[1:])))
        mode='PID';mode_start=clear_start=None;turn_sign=None;turning=False;linstate=angstate=(0.,0.,None);settled=False;expected_switches=[];state_ok=True;pose_err=[];corridor_err=[];pid_err=[];fuzzy_err=[];rule_counts={'linear':Counter(),'angular':Counter()};decision_scan_delta=[];pose_scan_time=[];activation_vectors=[];fuzzy_outputs=[]
        for r in steps:
            sx,sy,sa,_,_=states[r['stamp_ns']];rho=math.hypot(cfg['target_odom_xy'][0]-sx,cfg['target_odom_xy'][1]-sy);alpha=wrap(math.atan2(cfg['target_odom_xy'][1]-sy,cfg['target_odom_xy'][0]-sx)-sa)
            pose_err.extend([abs(rho-r['rho']),abs(wrap(alpha-r['alpha'])),abs(sx-r['odom']['x']),abs(sy-r['odom']['y']),abs(wrap(sa-r['odom']['yaw']))])
            scan,sectors,points,invalid=scan_data[r['scan_id']];front=sectors['front']['distance'];left=sectors['left']['distance'];right=sectors['right']['distance'];cor=corridor(points,rho,alpha,cfg['corridor_half_width_m'],scan['range_max'])
            corridor_err.extend([compare(cor,r['corridor']),compare(sectors,r['sector_metrics'])]);state_ok &= r['scan_stamp_ns']==stamp(scan['header']['stamp']);pose_scan_time.append((r['stamp_ns']-r['scan_stamp_ns'])/1e9);decision_scan_delta.append(r['scan_age_sim_s'])
            if rho<=cfg['rho_tolerance_m']:
                state_ok &= r['state']=='SETTLING' and r['v']==r['w']==0. and r['linear'] is r['angular'] is r['fuzzy'] is None;linstate=angstate=(0.,0.,None);settled=True;continue
            if settled:linstate=angstate=(0.,0.,None);settled=False
            emergency=front<cfg['emergency_front_m'];newmode=mode
            if mode=='PID' and (emergency or front<cfg['avoid_enter_front_m'] and not cor['clear']):newmode='AVOID'
            elif mode=='AVOID':
                if front>cfg['avoid_exit_front_m'] and cor['clear']:
                    if clear_start is None:clear_start=r['t_sim']
                else:clear_start=None
                if clear_start is not None and r['t_sim']-clear_start>=cfg['clear_hold_s'] and r['t_sim']-mode_start>=cfg['avoid_min_s']:newmode='PID'
            if newmode!=mode:
                expected_switches.append((mode,newmode,r['t_sim'],r['scan_id']));mode=newmode;mode_start=r['t_sim'];clear_start=None;linstate=angstate=(0.,0.,None);turning=False
                if mode=='AVOID':turn_sign=1 if left>=right else -1
            state_ok &= r['mode']==mode and r['turn_sign']==turn_sign and r['emergency_override']==(emergency and mode=='AVOID')
            if mode=='PID':
                if turning and abs(alpha)<cfg['turn_release_rad']:turning=False
                elif not turning and abs(alpha)>cfg['turn_enter_rad']:turning=True
                le,linstate=pid_expected(r['rho'],r['dt'],cfg['pid_linear'],linstate,False,not turning);ae,angstate=pid_expected(r['alpha'],r['dt'],cfg['pid_angular'],angstate,True,True)
                pid_err.extend([compare(le,r['linear']),compare(ae,r['angular']),abs(le['output']-r['v']),abs(ae['output']-r['w'])]);state_ok &= r['state']==('PID_ALIGN' if turning else 'PID_APPROACH') and r['fuzzy'] is None
                for channel,expected in [('linear',le),('angular',ae)]:
                    for term in ['p','i','d']:pid_activity[channel][term]=max(pid_activity[channel][term],abs(expected[term]))
            else:
                side=right if turn_sign==1 else left;key=(front,side)
                if key not in fuzzy_cache:fuzzy_cache[key]=fuzzy(front,side,cfg['fuzzy_avoid'])
                expect,exact=fuzzy_cache[key];fuzzy_err.append(compare(expect,r['fuzzy']));ve=0. if emergency else expect['linear']['defuzzified'];we=turn_sign*(cfg['emergency_w_rad_s'] if emergency else expect['angular']['defuzzified']);fuzzy_err.extend([abs(ve-r['v']),abs(we-r['w'])]);state_ok &= r['state']==('AVOID_EMERGENCY' if emergency else 'AVOID_FUZZY') and r['linear'] is r['angular'] is None
                activation_vectors.append(tuple(rule['activation'] for rule in expect['angular']['rules']));fuzzy_outputs.append((r['v'],r['w']))
                for channel in ['linear','angular']:
                    quad[channel].append(abs(expect[channel]['defuzzified']-exact[channel]))
                    for rule in expect[channel]['rules']:
                        if rule['activation']>0:rule_counts[channel][rule['index']]+=1;rule_activity[channel][rule['index']]+=1
        actual_switches=[(r['previous'],r['mode'],r['t_sim'],r['scan_id']) for r in events if r['event']=='mode_change']
        check(prefix+'pose_goal_errors_recalculated',max(pose_err+[0.])<=TOL)
        check(prefix+'corridor_and_sector_evidence_recalculated',max(corridor_err+[0.])<=TOL)
        check(prefix+'mode_switch_hysteresis_gate_reset_recalculated',state_ok and expected_switches==actual_switches)
        check(prefix+'PID_all_components_recalculated',max(pid_err+[0.])<=TOL)
        check(prefix+'Fuzzy_all_memberships_rules_moments_outputs_recalculated',max(fuzzy_err+[0.])<=TOL)
        check(prefix+'sensor_ages_within_watchdog',all(r['scan_age_wall_s']<=cfg['scan_stale_wall_s'] and r['scan_age_sim_s']<=cfg['scan_stale_sim_s'] for r in steps))
        if cfg['obstacles']:
            signs=[r['turn_sign'] for r in events if r['event']=='mode_change' and r['mode']=='AVOID']
            check(prefix+'required_PID_AVOID_PID_and_sensor_causality',len(actual_switches)>=2 and actual_switches[0][1]=='AVOID' and actual_switches[-1][1]=='PID' and signs[0]==cfg['expected_turn_sign'] and len(set(activation_vectors))>1 and len(set(fuzzy_outputs))>1)
        else:check(prefix+'no_artificial_avoidance_without_obstacles',not actual_switches and not fuzzy_outputs)
        published={r['odom_stamp_ns']:r for r in commands if r['reason']=='hybrid_new_odom'}
        check(prefix+'computed_commands_published',all(r['stamp_ns'] in published and r['v']==published[r['stamp_ns']]['v'] and r['w']==published[r['stamp_ns']]['w'] for r in steps if r['state']!='SETTLING'))
        check(prefix+'finite_bounded_commands',all(math.isfinite(r['v']) and math.isfinite(r['w']) and 0<=r['v']<=.15 and abs(r['w'])<=.8 for r in commands))
        maxwheel=max(max(abs(r['wheel_left_rad_s']),abs(r['wheel_right_rad_s'])) for r in truth);wheel_err=max(max(abs(r['wheel_left_rad_s']-(r['applied_v']-.5*nominal*r['applied_w'])/radius),abs(r['wheel_right_rad_s']-(r['applied_v']+.5*nominal*r['applied_w'])/radius)) for r in truth)
        check(prefix+'applied_twist_to_wheels_and_limits',maxwheel<=wheel_limit and wheel_err<=TOL)
        published_pairs={(r['v'],r['w']) for r in commands}|{(0.,0.)}
        check(prefix+'driver_applies_only_published_twists_or_zero',all((r['applied_v'],r['applied_w']) in published_pairs for r in truth))
        ox,oy=origin['truth_world_position'][:2];oa=origin['truth_world_yaw'];c,s=math.cos(oa),math.sin(oa)
        xy=[(c*(r['x']-ox)+s*(r['y']-oy),-s*(r['x']-ox)+c*(r['y']-oy)) for r in truth]
        error=[math.dist(p,cfg['target_odom_xy']) for p in xy];drift=[math.dist(p,states[r['stamp_ns']][:2]) for p,r in zip(xy,truth)];path=sum(math.dist(a,b) for a,b in zip(xy,xy[1:]));maxstep=max(math.dist(a,b) for a,b in zip(xy,xy[1:]));tilt=max(math.acos(clamp(r['orientation_matrix'][8],-1.,1.)) for r in truth);tilted_bound=max(bounds)+.21*math.sin(tilt)
        check(prefix+'physical_motion_without_pose_jumps',path>.05 and maxstep<.02)
        check(prefix+'circle_contains_observed_tilted_body',tilted_bound<=cfg['conservative_base_radius_m'])
        clearance=[min(box_distance(r['x'],r['y'],box)-cfg['conservative_base_radius_m'] for box in cfg['obstacles']) for r in truth] if cfg['obstacles'] else []
        contacts=[(r,point) for r in truth for point in r['contacts']];obstacle_contacts=[];elevated=[]
        for r,contact in contacts:
            p=contact['point']
            if p[2]>.025:elevated.append((r['stamp_ns'],p))
            for box in cfg['obstacles']:
                if all(abs(p[i]-box['center'][i])<=box['size'][i]/2+.001 for i in range(3)):obstacle_contacts.append((r['stamp_ns'],p,box['name']))
        check(prefix+'raw_contacts_classified_no_obstacle_contact',len(contacts)>0 and not obstacle_contacts and not elevated)
        if clearance:check(prefix+'diagnostic_body_clearance',min(clearance)>=cfg['minimum_diagnostic_clearance_m'],{'minimum_m':min(clearance)})
        terminal=next(r for r in events if r['event']=='terminal');terminal_commands=[r for r in commands if r['monotonic']>=terminal['monotonic']]
        check(prefix+'terminal_zero_and_hold',len(terminal_commands)>0 and all(r['v']==r['w']==0 for r in terminal_commands) and controller['finished_clock']-controller['terminal_clock']>=1.)
        stop=[r for r in truth if r['stamp_ns']>=truth[-1]['stamp_ns']-500_000_000];stop_v=max(math.hypot(r['velocity_world'][0],r['velocity_world'][1]) for r in stop);stop_w=max(abs(r['velocity_world'][5]) for r in stop)
        check(prefix+'physical_stop_final_half_second',stop_v<.005 and stop_w<.005 and all(r['applied_v']==r['applied_w']==0 for r in stop))
        terminal_ns=round(terminal['clock_sim_s']*1e9);after=[r for r in truth if r['stamp_ns']>=terminal_ns];first_zero=next((r for r in after if r['applied_v']==r['applied_w']==0),None);stable=None
        for i,r in enumerate(after):
            window=[v for v in after[i:] if v['stamp_ns']<=r['stamp_ns']+500_000_000]
            if window[-1]['stamp_ns']-window[0]['stamp_ns']>=500_000_000 and all(math.hypot(v['velocity_world'][0],v['velocity_world'][1])<.005 and abs(v['velocity_world'][5])<.005 for v in window):stable=r;break
        check(prefix+'zero_application_and_stable_window_observed',first_zero is not None and stable is not None)
        final_odom=states[truth[-1]['stamp_ns']];final_odom_error=math.dist(final_odom[:2],cfg['target_odom_xy']);settling=[r for r in steps if r['state']=='SETTLING'];settling_duration=settling[-1]['t_sim']-settling[0]['t_sim'] if settling else 0.;failure={}
        if cfg['expected_terminal']=='ARRIVED':
            check(prefix+'sustained_odometry_arrival',settling_duration>=cfg['settle_s'] and final_odom_error<=cfg['rho_tolerance_m'] and all(r['rho']<=cfg['rho_tolerance_m'] for r in settling))
            check(prefix+'physical_arrival_diagnostic',error[-1]<=cfg['truth_diagnostic_tolerance_m'])
        elif name in ['scan_loss','odom_loss']:
            label=name.split('_')[0];rows=scans if label=='scan' else odom;injection=next(r for r in events if r['event']=='injected_'+name);dropped=[r for r in rows if r['acceptance_reason']=='injected_drop'];last=max((r for r in rows if r['accepted_for_control']),key=lambda r:r['received_monotonic']);age=terminal['monotonic']-last['received_monotonic'];sim_age=terminal['clock_sim_s']-stamp(last['header']['stamp'])/1e9
            check(prefix+'loss_injected_original_publisher_continues',len(dropped)>0 and max(stamp(r['header']['stamp']) for r in rows)>injection['received_stamp_ns'])
            check(prefix+'watchdog_condition_true',age>=cfg[label+'_stale_wall_s'] or sim_age>=cfg[label+'_stale_sim_s'])
            trigger=terminal['trigger'];limit=cfg[label+'_stale_wall_s'] if trigger['clock']=='monotonic_wall' else cfg[label+'_stale_sim_s']
            check(prefix+'watchdog_trigger_consistent',trigger['clock'] in ['monotonic_wall','simulation'] and trigger['age_s']>=limit and not settling)
            failure={'injection_last_clock_s':injection['clock_sim_s'],'injection_message_stamp_s':injection['received_stamp_ns']/1e9,'last_accepted_stamp_s':stamp(last['header']['stamp'])/1e9,'wall_age_at_terminal_s':age,'sim_age_at_terminal_s':sim_age,'last_accepted_to_zero_command_wall_s':terminal_commands[0]['monotonic']-last['received_monotonic'],'trigger':trigger}
        else:
            elapsed=terminal['clock_sim_s']-stamp(odom[0]['header']['stamp'])/1e9;check(prefix+'timeout_prespecified_no_false_arrival',cfg['sim_timeout_s']<=elapsed<=cfg['sim_timeout_s']+.2 and not settling and final_odom_error>cfg['rho_tolerance_m']);failure={'elapsed_sim_s':elapsed}
        counts[name]={'native_encoders':len(enc),'native_truth':len(truth),'odometry_received':len(odom),'scans_received':len(scans),'scans_accepted':sum(r['accepted_for_control'] for r in scans),'native_acquisitions':len(acquisitions),'hybrid_steps':len(steps),'PID_steps':sum(r['mode']=='PID' and r['state']!='SETTLING' for r in steps),'AVOID_steps':sum(r['mode']=='AVOID' and r['state']!='SETTLING' for r in steps),'commands':len(commands),'raw_contact_points':len(contacts)}
        metrics[name]={'terminal':controller['terminal'],'final_odom_error_m':final_odom_error,'final_truth_error_m':error[-1],'final_truth_xy_aligned':xy[-1],'truth_path_m':path,'truth_yaw_travel_rad':sum(abs(wrap(b['yaw']-a['yaw'])) for a,b in zip(truth,truth[1:])),'control_to_terminal_s':terminal['clock_sim_s']-steps[0]['t_sim'],'maximum_physical_step_m':maxstep,'max_encoder_recalculation_error':max(integration),'max_PID_recalculation_error':max(pid_err+[0.]),'max_Fuzzy_recalculation_error':max(fuzzy_err+[0.]),'encoder_truth_xy_difference_m':stats(drift),'minimum_body_clearance_m':min(clearance) if clearance else None,'max_tilt_degrees':math.degrees(tilt),'tilted_conservative_radius_m':tilted_bound,'obstacle_contact_count':len(obstacle_contacts),'elevated_contact_count':len(elevated),'mode_transitions':[r for r in events if r['event']=='mode_change'],'rule_activation_counts':{k:dict(v) for k,v in rule_counts.items()},'distinct_fuzzy_activation_vectors':len(set(activation_vectors)),'distinct_fuzzy_commands':len(set(fuzzy_outputs)),'scan_pose_stamp_delta_s':stats(pose_scan_time),'scan_clock_age_s':stats(decision_scan_delta),'settling_duration_s':settling_duration,'max_wheel_rate_rad_s':maxwheel,'terminal_to_zero_command_wall_s':terminal_commands[0]['monotonic']-terminal['monotonic'],'stop_dynamics':{'reference':'last clock received at terminal; includes callback/transport scheduling','terminal_clock_s':terminal['clock_sim_s'],'received_clock_to_first_applied_zero_s':(first_zero['stamp_ns']-terminal_ns)/1e9 if first_zero else None,'received_clock_to_stable_half_second_s':(stable['stamp_ns']-terminal_ns)/1e9 if stable else None,'physical_path_after_terminal_received_clock_m':sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(after,after[1:])),'final_half_second_max_xy_speed_m_s':stop_v,'final_half_second_max_wz_rad_s':stop_w},'failure':failure}
        metrics[name]['scan_capture_boundaries_ns']=scan_capture_boundaries
        metrics[name]['state_counts']=dict(Counter(r['state'] for r in steps))
        metrics[name]['emergency_override_steps']=sum(bool(r.get('emergency_override')) for r in steps)
        avoidance_intervals=[]
        for enter,leave in zip(actual_switches[::2],actual_switches[1::2]):
            segment=[r for r in truth if round(enter[2]*1e9)<=r['stamp_ns']<=round(leave[2]*1e9)]
            avoidance_intervals.append({'start_sim_s':enter[2],'end_sim_s':leave[2],'truth_path_m':sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(segment,segment[1:]))})
        metrics[name]['avoidance_intervals']=avoidance_intervals
        for p in folder.iterdir():
            if p.is_file() and p.suffix in ['.json','.jsonl','.wbt','.urdf']:hashes[p.relative_to(ROOT).as_posix()]=sha(p)
        for p in (folder/'scripts').glob('*.py'):hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    check('same_controller_and_driver_across_scenarios',len(controller_hashes)==len(driver_hashes)==1)
    check('P_I_D_terms_nonzero_in_observed_control',all(v>0 for terms in pid_activity.values() for v in terms.values()))
    check('all_four_Fuzzy_rules_observed_in_both_channels',all(set(counts)=={0,1,2,3} for counts in rule_activity.values()))
    model=protocol['base']['fuzzy_avoid'];samples={v:sorted(set([.12,3.5]+[float(x) for spec in terms.values() for x in spec[1:]])) for v,terms in model['input_memberships'].items()}
    for v,points in list(samples.items()):samples[v]=sorted(set(points+[(a+b)/2 for a,b in zip(points,points[1:])]))
    grid=[fuzzy(f,s,model)[0] for f in samples['front'] for s in samples['side']]
    check('fuzzy_domain_knots_and_interval_midpoints_covered',all(max(r['memberships']['front'].values())>0 and max(r['memberships']['side'].values())>0 and r['linear']['area']>0 and r['angular']['area']>0 for r in grid))
    check('fuzzy_output_limits_and_all_rules_reachable',all(0<=r['linear']['defuzzified']<=.1 and -.5<=r['angular']['defuzzified']<=.65 for r in grid) and all(any(r[ch]['rules'][i]['activation']>0 for r in grid) for ch in ['linear','angular'] for i in range(4)))
    check('relative_steering_sign_matches_wall_following',fuzzy(.2,.5,model)[0]['angular']['defuzzified']>0 and fuzzy(2.,.2,model)[0]['angular']['defuzzified']>0 and fuzzy(2.,2.,model)[0]['angular']['defuzzified']<0)
    provenance_path=ROOT/'resultados/provenance_checks.json'
    if provenance_path.exists():
        provenance=read(provenance_path)
        check('executor_frozen_attempt_hashes_match_current_files',all(sha(ROOT/r['path'])==r['sha256'] for r in provenance['frozen_attempt_files']))
        check('executor_derived_hashes_match_current_files',all(sha(ROOT/r['path'])==r['sha256'] for r in provenance['derived_files']))
        for r in provenance['frozen_attempt_files']+provenance['derived_files']:hashes[r['path']]=sha(ROOT/r['path'])
        cleanup=read(ROOT/'resultados/process_cleanup.json')
        check('recorded_postrun_cleanup_has_no_remaining_groups',cleanup['all_recorded_groups_absent'] and not cleanup['remaining_processes'] and len(cleanup['recorded_groups'])==18)
        hashes['resultados/process_cleanup.json']=sha(ROOT/'resultados/process_cleanup.json')
    if (ROOT/'plot_manifest.json').exists():
        plots=read(ROOT/'plot_manifest.json');check('plot_source_hashes',all(sha(ROOT/p)==h for p,h in plots['sources_sha256'].items()));check('plot_output_hashes',all(sha(ROOT/r['path'])==r['sha256'] for r in plots['outputs']))
        for r in plots['outputs']:hashes[r['path']]=sha(ROOT/r['path'])
        for p in [ROOT/'plot_manifest.json',ROOT/'plot_hibrido.py']:hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    for p in (ROOT/'assets').rglob('*'):
        if p.is_file():hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    for p in (ROOT/'fontes').rglob('*'):
        if p.is_file():hashes[p.relative_to(ROOT).as_posix()]=sha(p)
    for n in ['resultados/selected_runs.json','resultados/predeclared_protocol.json','resultados/summary.json','resultados/inference_contract_checks.json','resultados/provenance_checks.json','audit_hibrido.py','METODO_E_CRITERIOS.md','README_EXECUCAO.md','ACHADOS_DA_EXECUCAO.md']:
        p=ROOT/n
        if p.exists():hashes[n]=sha(p)
    report={'all_passed':all(r['passed'] for r in checks),'check_count':len(checks),'failed_count':sum(not r['passed'] for r in checks),'checks':checks,'counts':counts,'metrics':metrics,'selected_runs':selected,'source_sha256':hashes,'tolerance_same_data':TOL,'rule_activation_counts':{k:dict(v) for k,v in rule_activity.items()},'centroid_quadrature_error_vs_exact':{k:stats(v) for k,v in quad.items()},'method':'Independent stdlib midpoint/sinc odometry; raw scan sectors/corridor; PID state recurrence; node-weight Mamdani quadrature and analytic centroid; physical geometry/contacts/stopping. No executor imports or simulation.','limitations':['Six deterministic cases; not universal stability, collision guarantee or global path planning.','Reactive scan snapshot is not motion-compensated to current odometry.','Noise zero, no localization correction or SLAM; encoder truth differences retained.','Clock received at terminal is not exact physical event time.','Sensor loss is controller-side rejection with raw publisher preserved.','No final orientation requirement.']}
    report['PID_maximum_absolute_terms']=pid_activity
    (ROOT/'AUDITORIA_INDEPENDENTE.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
    print(json.dumps({'all_passed':report['all_passed'],'check_count':len(checks),'failed':[r for r in checks if not r['passed']],'counts':counts,'metrics':metrics},ensure_ascii=False,indent=2,allow_nan=False))
    return 0 if report['all_passed'] else 1

if __name__=='__main__':raise SystemExit(main())
