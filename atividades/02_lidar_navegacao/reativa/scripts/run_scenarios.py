#!/usr/bin/env python3
import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import traceback

ROOT=Path(__file__).resolve().parents[1]
WEBOTS=Path(os.environ.get('WEBOTS_HOME', '/usr/local/webots'))
SCENARIOS={
 'free': {'duration':8.0,'obstacles':[],'expected_turn':None,'drop_after':None},
 'front_exit_left': {'duration':25.0,'obstacles':[{'name':'front','center':[1.3,0,.25],'size':[.4,.6,.5]},{'name':'right_side','center':[.7,-.55,.25],'size':[1.4,.3,.5]}],'expected_turn':'TURN_LEFT','drop_after':None},
 'front_exit_right': {'duration':25.0,'obstacles':[{'name':'front','center':[1.3,0,.25],'size':[.4,.6,.5]},{'name':'left_side','center':[.7,.55,.25],'size':[1.4,.3,.5]}],'expected_turn':'TURN_RIGHT','drop_after':None},
 'scan_loss': {'duration':8.0,'obstacles':[],'expected_turn':None,'drop_after':4.0},
 'no_initial_scan': {'duration':3.0,'obstacles':[],'expected_turn':None,'drop_after':0.0}
}

def utc(): return dt.datetime.now(dt.timezone.utc).isoformat()
def digest(path): return hashlib.sha256(path.read_bytes()).hexdigest()

def create_world(folder,config):
    burger=ROOT/'assets/webots/projects/robots/robotis/turtlebot/protos/TurtleBot3Burger.proto'
    lds=ROOT/'assets/webots/projects/devices/robotis/protos/RobotisLds01.proto'
    text=f'''#VRML_SIM R2025a utf8
EXTERNPROTO "{burger}"
EXTERNPROTO "{lds}"
WorldInfo {{ basicTimeStep 20 randomSeed 187 }}
Viewpoint {{ orientation 0.4 -0.8 -0.4 2.3 position 4 -5 6 }}
Background {{ skyColor [0.8 0.85 0.9] }}
DirectionalLight {{ direction -1 -1 -2 intensity 1 }}
DEF FLOOR Solid {{ translation 0 0 -0.05 children [ Shape {{ appearance PBRAppearance {{ baseColor 0.7 0.7 0.7 roughness 1 metalness 0 }} geometry Box {{ size 12 12 0.1 }} }} ] boundingObject Box {{ size 12 12 0.1 }} }}
DEF BURGER TurtleBot3Burger {{ translation 0 0 0 name "TurtleBot3Burger" controller "<extern>" supervisor TRUE extensionSlot [ RobotisLds01 {{ noise 0 }} ] }}
'''
    for obstacle in config['obstacles']:
        xyz=' '.join(map(str,obstacle['center'])); size=' '.join(map(str,obstacle['size']))
        text+=f'DEF {obstacle["name"].upper()} Solid {{ translation {xyz} name "{obstacle["name"]}" children [ Shape {{ appearance PBRAppearance {{ baseColor 0.8 0.25 0.1 roughness 1 metalness 0 }} geometry Box {{ size {size} }} }} ] boundingObject Box {{ size {size} }} }}\n'
    (folder/'scenario.wbt').write_text(text)
    (folder/'robot.urdf').write_text('''<?xml version="1.0"?><robot name="TurtleBot3 Burger local practice"><webots>
<device reference="LDS-01" type="Lidar"><ros><enabled>true</enabled><updateRate>10</updateRate><topicName>/mestrado_desvio/scan</topicName><alwaysOn>true</alwaysOn><frameName>LDS-01</frameName></ros></device>
<plugin type="wheel_driver.WheelDriver"/>
</webots></robot>''')

def run_scenario(attempt,name,index):
    folder=attempt/name; folder.mkdir()
    config=dict(SCENARIOS[name]); config.update(name=name,model='official Webots R2025a TurtleBot3Burger',sensor_noise=0,conservative_base_radius_m=.12,scan_sensor_translation_in_base=[-.03,0,.173],pose_used_by_controller=False)
    create_world(folder,config)
    (folder/'config.json').write_text(json.dumps(config,indent=2)+'\n')
    env=os.environ.copy(); env.update(ROS_DOMAIN_ID=str(188+index),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOCALHOST_ONLY='1',LIBGL_ALWAYS_SOFTWARE='1',WEBOTS_HOME=str(WEBOTS),PYTHONPATH=str(attempt/'scripts')+os.pathsep+env.get('PYTHONPATH',''),ROS_LOG_DIR=str(folder/'ros_logs'),WEBOTS_DISABLE_SAVE_SCREEN_PERSPECTIVE='1')
    port=14880+index
    processes=[]; logs=[]; metadata={'started_utc':utc(),'scenario':name,'ros_domain_id':188+index,'webots_port':port,'commands':[],'hashes':{p.name:digest(p) for p in folder.iterdir() if p.is_file()}}
    def start(label,argv,override=None):
        handle=(folder/(label+'.log')).open('w');logs.append(handle)
        process=subprocess.Popen(argv,env=override or env,cwd=folder,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append((label,process));metadata['commands'].append({'label':label,'argv':argv,'pid':process.pid});return process
    code=1
    try:
        webots=start('webots',['xvfb-run','-a',str(WEBOTS/'webots'),'--batch','--mode=realtime','--no-rendering','--stdout','--stderr',f'--port={port}',str(folder/'scenario.wbt')])
        driverenv=env.copy();driverenv['WEBOTS_HOME']='/opt/ros/jazzy'
        driver=start('driver',['/opt/ros/jazzy/share/webots_ros2_driver/scripts/webots-controller','--robot-name=TurtleBot3Burger','--protocol=ipc',f'--port={port}','ros2','--ros-args','-p',f'robot_description:={folder/"robot.urdf"}','-p','set_robot_state_publisher:=false'],driverenv)
        args=['python3',str(attempt/'scripts/reactive_controller.py'),'--folder',str(folder),'--scenario',name,'--duration',str(config['duration'])]
        if config['drop_after'] is not None: args+=['--drop-after',str(config['drop_after'])]
        controller=start('controller',args)
        code=controller.wait(timeout=180)
        metadata['controller_exit_code']=code
    except Exception:
        metadata['exception']=traceback.format_exc();print(metadata['exception'],flush=True)
    finally:
        cleanup=[]
        for label,p in reversed(processes):
            entry={'label':label,'pgid':p.pid,'initial_poll':p.poll()}
            try: os.killpg(p.pid,signal.SIGTERM)
            except ProcessLookupError: pass
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=3)
            time.sleep(.2)
            try:os.killpg(p.pid,signal.SIGKILL);entry['group_killed']=True
            except ProcessLookupError:entry['group_killed']=False
            entry['exit_code']=p.returncode;cleanup.append(entry)
        for handle in logs:handle.close()
        metadata.update(finished_utc=utc(),cleanup=cleanup,result_code=code)
        (folder/'execution.json').write_text(json.dumps(metadata,indent=2)+'\n')
    return code

def main():
    p=argparse.ArgumentParser();p.add_argument('--scenarios',nargs='+',choices=list(SCENARIOS),default=list(SCENARIOS));args=p.parse_args()
    attempt=ROOT/'attempts'/dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ');attempt.mkdir();(attempt/'scripts').mkdir()
    for script in Path(__file__).parent.glob('*.py'):shutil.copy2(script,attempt/'scripts'/script.name)
    (attempt/'snapshot_hashes.json').write_text(json.dumps({p.name:digest(p) for p in (attempt/'scripts').glob('*.py')},indent=2)+'\n')
    results=[]
    for i,name in enumerate(args.scenarios):
        print('START',attempt,name,flush=True);code=run_scenario(attempt,name,i);results.append({'scenario':name,'exit_code':code,'folder':str(attempt/name)});print('FINISH',name,code,flush=True)
        if code:break
    (attempt/'run_results.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(results,indent=2),flush=True)

if __name__=='__main__':main()
