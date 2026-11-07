#!/usr/bin/env python3
from pathlib import Path
import datetime as dt
import hashlib
import json
import os
import shutil
import signal
import subprocess
import time
import traceback

ROOT=Path(__file__).resolve().parents[1]
WEBOTS=Path(os.environ.get('WEBOTS_HOME', '/usr/local/webots'))
OBSTACLES=[
 {'name':'wall_back','center':[-1.55,.75,.35],'size':[.1,4.6,.7]},
 {'name':'wall_front','center':[4.05,.75,.35],'size':[.1,4.6,.7]},
 {'name':'wall_bottom','center':[1.25,-1.55,.35],'size':[5.7,.1,.7]},
 {'name':'wall_top','center':[1.25,3.05,.35],'size':[5.7,.1,.7]},
 {'name':'box_front','center':[1.3,0,.25],'size':[.4,.6,.5]},
 {'name':'side_barrier','center':[.7,-.55,.25],'size':[1.4,.3,.5]}
]
def utc():return dt.datetime.now(dt.timezone.utc).isoformat()
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def world(folder):
    burger=ROOT/'assets/webots/projects/robots/robotis/turtlebot/protos/TurtleBot3Burger.proto';lds=ROOT/'assets/webots/projects/devices/robotis/protos/RobotisLds01.proto'
    text=f'''#VRML_SIM R2025a utf8
EXTERNPROTO "{burger}"
EXTERNPROTO "{lds}"
WorldInfo {{ basicTimeStep 20 randomSeed 198 }}
Viewpoint {{ orientation 0.4 -0.8 -0.4 2.3 position 5 -6 7 }}
Background {{ skyColor [0.8 0.85 0.9] }}
DirectionalLight {{ direction -1 -1 -2 intensity 1 }}
DEF FLOOR Solid {{ translation 0 0 -0.05 children [ Shape {{ appearance PBRAppearance {{ baseColor 0.7 0.7 0.7 roughness 1 metalness 0 }} geometry Box {{ size 14 14 0.1 }} }} ] boundingObject Box {{ size 14 14 0.1 }} }}
DEF BURGER TurtleBot3Burger {{ translation 0 0 0 name "TurtleBot3Burger" controller "<extern>" supervisor TRUE extensionSlot [ RobotisLds01 {{ noise 0 }} ] }}
'''
    for o in OBSTACLES:
        xyz=' '.join(map(str,o['center']));size=' '.join(map(str,o['size']))
        text+=f'DEF {o["name"].upper()} Solid {{ translation {xyz} name "{o["name"]}" children [ Shape {{ appearance PBRAppearance {{ baseColor 0.8 0.25 0.1 roughness 1 metalness 0 }} geometry Box {{ size {size} }} }} ] boundingObject Box {{ size {size} }} }}\n'
    (folder/'scenario.wbt').write_text(text)
    (folder/'robot.urdf').write_text('''<?xml version="1.0"?><robot name="TurtleBot3 Burger encoder mapping"><webots>
<device reference="LDS-01" type="Lidar"><ros><enabled>false</enabled></ros></device>
<plugin type="odom_driver.OdomDriver"/>
</webots></robot>''')
    (folder/'geometry.json').write_text(json.dumps({'frame':'world','obstacles':OBSTACLES,'base_initial_world_xyz':[0,0,0],'base_initial_world_yaw':0,'floor_z':0,'floor_size':[14,14],'noise':0,'mapping_plane':'odom XY; sensor points retain z'},indent=2)+'\n')

def main():
    attempt=ROOT/'attempts'/dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ');attempt.mkdir(parents=True);(attempt/'scripts').mkdir();(attempt/'controller').mkdir();world(attempt)
    for p in Path(__file__).parent.glob('*.py'):shutil.copy2(p,attempt/'scripts'/p.name)
    env=os.environ.copy();env.update(ROS_DOMAIN_ID='198',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOCALHOST_ONLY='1',LIBGL_ALWAYS_SOFTWARE='1',WEBOTS_HOME=str(WEBOTS),PYTHONPATH=str(attempt/'scripts')+os.pathsep+env.get('PYTHONPATH',''),ROS_LOG_DIR=str(attempt/'ros_logs'),MESTRADO_MAP_RUN=str(attempt),WEBOTS_DISABLE_SAVE_SCREEN_PERSPECTIVE='1')
    processes=[];logs=[];metadata={'started_utc':utc(),'environment':{k:env[k] for k in ['ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_LOCALHOST_ONLY','LIBGL_ALWAYS_SOFTWARE']},'webots_port':14898,'duration_sim_s':35,'commands':[],'snapshot_hashes':{p.name:digest(p) for p in (attempt/'scripts').glob('*.py')},'world_sha256':digest(attempt/'scenario.wbt')};code=1
    def start(label,argv,override=None):
        h=(attempt/(label+'.log')).open('w');logs.append(h);p=subprocess.Popen(argv,cwd=attempt,env=override or env,stdout=h,stderr=subprocess.STDOUT,start_new_session=True);processes.append((label,p));metadata['commands'].append({'label':label,'argv':argv,'pid':p.pid});return p
    def stop(p):
        if p.poll() is None:
            try:os.killpg(p.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=3)
    try:
        version=subprocess.run([str(WEBOTS/'webots'),'--version'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=10);metadata['webots_version']=version.stdout.strip()
        metadata['packages']=subprocess.check_output(['dpkg-query','-W','ros-jazzy-webots-ros2-driver','ros-jazzy-webots-ros2-turtlebot','ros-jazzy-tf2-ros','ros-jazzy-rclpy'],text=True).strip()
        start('webots',['xvfb-run','-a',str(WEBOTS/'webots'),'--batch','--mode=realtime','--no-rendering','--stdout','--stderr','--port=14898',str(attempt/'scenario.wbt')])
        mapper=start('mapper',['python3',str(attempt/'scripts/map_collector.py'),'--folder',str(attempt)])
        controller=start('controller',['python3',str(attempt/'scripts/reactive_controller.py'),'--folder',str(attempt/'controller'),'--scenario','mapping_room','--duration','35'])
        time.sleep(.5)
        driverenv=env.copy();driverenv['WEBOTS_HOME']='/opt/ros/jazzy'
        driver=start('driver',['/opt/ros/jazzy/share/webots_ros2_driver/scripts/webots-controller','--robot-name=TurtleBot3Burger','--protocol=ipc','--port=14898','ros2','--ros-args','-p',f'robot_description:={attempt/"robot.urdf"}','-p','set_robot_state_publisher:=false'],driverenv)
        end=time.monotonic()+160
        while controller.poll() is None and time.monotonic()<end:
            if driver.poll() is not None or mapper.poll() is not None:raise RuntimeError('Driver or mapper exited before controller completion')
            time.sleep(.2)
        if controller.poll() is None:raise TimeoutError('Controller did not finish within wall-time limit')
        metadata['controller_exit_code']=controller.returncode
        if controller.returncode:raise RuntimeError('Controller failed')
        # Motors have been commanded zero for one second; stop sensor producer,
        # then drain mapper callbacks to preserve the final scan/TF pairs.
        stop(driver);time.sleep(.3);(attempt/'STOP_COLLECTOR').write_text('Sensor producer stopped; drain and finalize.\n')
        code=mapper.wait(timeout=15);metadata['mapper_exit_code']=code
        if code:raise RuntimeError('Mapper failed')
        summary=json.loads((attempt/'mapping_summary.json').read_text())
        if not summary['all_scans_transformed']:raise RuntimeError('Some scans lacked exact-time transforms/truth')
        for name in ['mapping_summary.json','sensor_config.json','odom_origin.json','geometry.json','points_odom.csv','coverage.csv']:
            shutil.copy2(attempt/name,ROOT/'resultados'/name)
        (ROOT/'resultados/selected_run.json').write_text(json.dumps({'folder':str(attempt.relative_to(ROOT)),'raw_data':str(attempt.relative_to(ROOT)),'world':str((attempt/'scenario.wbt').relative_to(ROOT))},indent=2)+'\n')
    except Exception:
        code=1;metadata['exception']=traceback.format_exc();print(metadata['exception'],flush=True)
    finally:
        cleanup=[]
        for label,p in reversed(processes):
            row={'label':label,'pgid':p.pid,'initial_poll':p.poll()};stop(p);time.sleep(.2)
            try:os.killpg(p.pid,signal.SIGKILL);row['remaining_group_killed']=True
            except ProcessLookupError:row['remaining_group_killed']=False
            row['exit_code']=p.returncode;cleanup.append(row)
        for h in logs:h.close()
        metadata.update(finished_utc=utc(),cleanup=cleanup,result_code=code);(attempt/'execution.json').write_text(json.dumps(metadata,indent=2)+'\n')
        print(json.dumps({'attempt':str(attempt),'code':code,'cleanup':cleanup},indent=2),flush=True)
    return code

if __name__=='__main__':raise SystemExit(main())
