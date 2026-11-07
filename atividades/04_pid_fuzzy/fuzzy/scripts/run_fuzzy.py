#!/usr/bin/env python3
from pathlib import Path
import argparse,datetime as dt,hashlib,json,os,shutil,signal,subprocess,time,traceback
from fuzzy_engine import LINEAR,ANGULAR
ROOT=Path(__file__).resolve().parents[1]
WEBOTS=Path(os.environ.get('WEBOTS_HOME', '/usr/local/webots'))
SCENARIOS={
    'straight':{'target_odom_xy':[1.2,0.],'expected_terminal':'ARRIVED'},
    'diagonal':{'target_odom_xy':[1.2,1.0],'expected_terminal':'ARRIVED'},
    'behind':{'target_odom_xy':[-.8,-.6],'expected_terminal':'ARRIVED'},
    'odom_loss':{'target_odom_xy':[1.2,0.],'expected_terminal':'ODOM_STALE','drop_odom_after_sim_s':3.0},
    'short_timeout':{'target_odom_xy':[3.,0.],'expected_terminal':'TIMEOUT','sim_timeout_s':2.0},
    'nan_input':{'target_odom_xy':[1.2,0.],'expected_terminal':'INVALID_ODOM','inject_nan_after_sim_s':3.0,'comparison_role':'separate safety regression, not a PID comparison'}}
BASE={'rho_tolerance_m':.035,'truth_diagnostic_tolerance_m':.08,'settle_s':.5,'terminal_hold_s':1.2,'warmup_s':.6,'odom_stale_wall_s':.5,'odom_stale_sim_s':.5,'max_control_dt_s':.2,'sim_timeout_s':45.,'wall_timeout_s':85.,'turn_enter_rad':.55,'turn_release_rad':.20,
      'fuzzy_linear':LINEAR, 'fuzzy_angular':ANGULAR}
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def utc():return dt.datetime.now(dt.timezone.utc).isoformat()
def config(name):return {'scenario':name,**BASE,**SCENARIOS[name],'seed':199,'target_frame':'odom','sensor_feedback':'wheel encoder odometry only; truth evaluation separate'}
def prepare(folder,name):
    (folder/'scenario.json').write_text(json.dumps(config(name),indent=2)+'\n')
    burger=ROOT/'assets/webots/projects/robots/robotis/turtlebot/protos/TurtleBot3Burger.proto';lds=ROOT/'assets/webots/projects/devices/robotis/protos/RobotisLds01.proto'
    (folder/'scenario.wbt').write_text(f'''#VRML_SIM R2025a utf8
EXTERNPROTO "{burger}"
EXTERNPROTO "{lds}"
WorldInfo {{ basicTimeStep 20 randomSeed 199 }}
Viewpoint {{ orientation 0.4 -0.8 -0.4 2.3 position 5 -6 7 }}
Background {{ skyColor [0.8 0.85 0.9] }}
DirectionalLight {{ direction -1 -1 -2 intensity 1 }}
DEF FLOOR Solid {{ translation 0 0 -0.05 children [ Shape {{ appearance PBRAppearance {{ baseColor 0.7 0.7 0.7 roughness 1 metalness 0 }} geometry Box {{ size 14 14 0.1 }} }} ] boundingObject Box {{ size 14 14 0.1 }} }}
DEF BURGER TurtleBot3Burger {{ translation 0 0 0 name "TurtleBot3Burger" controller "<extern>" supervisor TRUE extensionSlot [ RobotisLds01 {{ noise 0 }} ] }}
''')
    (folder/'robot.urdf').write_text('''<?xml version="1.0"?><robot name="TurtleBot3 Burger Fuzzy"><webots><device reference="LDS-01" type="Lidar"><ros><enabled>false</enabled></ros></device><plugin type="fuzzy_odom_driver.OdomDriver"/></webots></robot>''')
    (folder/'geometry.json').write_text(json.dumps({'frame':'world','obstacles':[],'floor_z':0,'floor_size':[14,14],'base_initial_world_xyz':[0,0,0],'base_initial_world_yaw':0,'lidar_enabled':False},indent=2)+'\n')

def run(name):
    folder=ROOT/'attempts'/(dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+name);folder.mkdir(parents=True);(folder/'scripts').mkdir();prepare(folder,name)
    for path in (ROOT/'scripts').glob('*.py'):shutil.copy2(path,folder/'scripts'/path.name)
    env=os.environ.copy();env.update(ROS_DOMAIN_ID='200',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOCALHOST_ONLY='1',LIBGL_ALWAYS_SOFTWARE='1',WEBOTS_HOME=str(WEBOTS),PYTHONPATH=str(folder/'scripts')+os.pathsep+env.get('PYTHONPATH',''),ROS_LOG_DIR=str(folder/'ros_logs'),MESTRADO_FUZZY_RUN=str(folder),WEBOTS_DISABLE_SAVE_SCREEN_PERSPECTIVE='1')
    processes=[];handles=[];code=1;metadata={'scenario':name,'started_utc':utc(),'environment':{k:env[k] for k in ['ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_LOCALHOST_ONLY','LIBGL_ALWAYS_SOFTWARE']},'webots_port':14920,'commands':[],'snapshot_hashes':{p.name:digest(p) for p in (folder/'scripts').glob('*.py')},'world_sha256':digest(folder/'scenario.wbt'),'scenario_sha256':digest(folder/'scenario.json')}
    def start(label,args,override=None):
        handle=(folder/(label+'.log')).open('w');handles.append(handle);p=subprocess.Popen(args,cwd=folder,env=override or env,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True);processes.append((label,p));metadata['commands'].append({'label':label,'argv':args,'pid':p.pid});return p
    def stop(p):
        if p.poll() is None:
            try:os.killpg(p.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=3)
    try:
        metadata['webots_version']=subprocess.check_output([str(WEBOTS/'webots'),'--version'],stderr=subprocess.STDOUT,text=True,timeout=10).strip()
        metadata['packages']=subprocess.check_output(['dpkg-query','-W','ros-jazzy-webots-ros2-driver','ros-jazzy-webots-ros2-turtlebot','ros-jazzy-rclpy','ros-jazzy-tf2-ros'],text=True).strip()
        start('webots',['xvfb-run','-a',str(WEBOTS/'webots'),'--batch','--mode=realtime','--no-rendering','--stdout','--stderr','--port=14920',str(folder/'scenario.wbt')])
        controller=start('controller',['python3',str(folder/'scripts/fuzzy_controller.py'),'--folder',str(folder)])
        time.sleep(.5);denv=env.copy();denv['WEBOTS_HOME']='/opt/ros/jazzy'
        driver=start('driver',['/opt/ros/jazzy/share/webots_ros2_driver/scripts/webots-controller','--robot-name=TurtleBot3Burger','--protocol=ipc','--port=14920','ros2','--ros-args','-p',f'robot_description:={folder/"robot.urdf"}','-p','set_robot_state_publisher:=false'],denv)
        deadline=time.monotonic()+100
        while controller.poll() is None and time.monotonic()<deadline:
            if driver.poll() is not None:raise RuntimeError('Driver exited early')
            time.sleep(.2)
        if controller.poll() is None:raise TimeoutError('Controller wall deadline')
        if controller.returncode:raise RuntimeError('Controller process failed')
        result=json.loads((folder/'controller_summary.json').read_text());metadata['terminal']=result['terminal'];metadata['expected_terminal']=SCENARIOS[name]['expected_terminal']
        code=0 if metadata['terminal']==metadata['expected_terminal'] else 2
    except Exception:metadata['exception']=traceback.format_exc();print(metadata['exception'],flush=True)
    finally:
        cleanup=[]
        for label,p in reversed(processes):
            row={'label':label,'pgid':p.pid,'initial_poll':p.poll()};stop(p);time.sleep(.2)
            try:os.killpg(p.pid,signal.SIGKILL);row['remaining_group_killed']=True
            except ProcessLookupError:row['remaining_group_killed']=False
            row['exit_code']=p.returncode;cleanup.append(row)
        for handle in handles:handle.close()
        metadata.update(result_code=code,finished_utc=utc(),cleanup=cleanup);(folder/'execution.json').write_text(json.dumps(metadata,indent=2)+'\n')
    print(json.dumps({'scenario':name,'folder':str(folder),'code':code,'terminal':metadata.get('terminal')},indent=2),flush=True)
    return folder,code

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--scenario',choices=list(SCENARIOS)+['all'],default='all');parser.add_argument('--declare-only',action='store_true');args=parser.parse_args()
    (ROOT/'resultados/predeclared_protocol.json').write_text(json.dumps({'declared_utc':utc(),'base':BASE,'scenarios':SCENARIOS,'fixed_memberships_and_rules_across_scenarios':True},indent=2)+'\n')
    if args.declare_only:return 0
    manifest_path=ROOT/'resultados/selected_runs.json';selected=json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    for name in (list(SCENARIOS) if args.scenario=='all' else [args.scenario]):
        folder,code=run(name)
        if code:return code
        selected[name]=str(folder.relative_to(ROOT));manifest_path.write_text(json.dumps(selected,indent=2)+'\n')
    return 0

if __name__=='__main__':raise SystemExit(main())
