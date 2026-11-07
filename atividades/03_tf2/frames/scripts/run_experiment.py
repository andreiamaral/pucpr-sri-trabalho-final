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
from build_world import build

ROOT=Path(__file__).resolve().parents[1]
def utc():return dt.datetime.now(dt.timezone.utc).isoformat()
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    attempt=ROOT/'attempts'/dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ');attempt.mkdir(parents=True);(attempt/'scripts').mkdir();capture=attempt/'captures';capture.mkdir()
    for path in Path(__file__).parent.glob('*.py'):shutil.copy2(path,attempt/'scripts'/path.name)
    world=attempt/'tf_demo.sdf';build(world)
    env=os.environ.copy();env.update(ROS_DOMAIN_ID='197',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOCALHOST_ONLY='1',GZ_PARTITION='tf_montagem_'+str(os.getpid()),GZ_IP='127.0.0.1',ROS_LOG_DIR=str(attempt/'ros_logs'))
    metadata={'started_utc':utc(),'environment':{k:env[k] for k in ('ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_LOCALHOST_ONLY','GZ_PARTITION','GZ_IP')},'world_sha256':digest(world),'snapshot_hashes':{p.name:digest(p) for p in (attempt/'scripts').glob('*.py')},'commands':[]}
    logs=[];processes=[];code=1
    def run(label,argv,timeout=10):
        r=subprocess.run(argv,cwd=attempt,env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=timeout);(attempt/(label+'.log')).write_text(r.stdout);return r
    def start(label,argv):
        h=(attempt/(label+'.log')).open('w');logs.append(h);p=subprocess.Popen(argv,cwd=attempt,env=env,stdout=h,stderr=subprocess.STDOUT,start_new_session=True);processes.append((label,p));metadata['commands'].append({'label':label,'argv':argv,'pid':p.pid});return p
    try:
        metadata['gazebo_version']=run('gazebo_version',['gz','sim','--versions']).stdout.strip()
        metadata['packages']=run('package_versions',['dpkg-query','-W','ros-jazzy-tf2-ros','ros-jazzy-ros-gz-bridge','ros-jazzy-rclpy']).stdout.strip()
        valid=run('sdf_validation',['gz','sdf','-k',str(world)])
        if valid.returncode:raise RuntimeError('SDF validation failed')
        start('gazebo',['gz','sim','-s','-r',str(world)])
        start('bridge',['ros2','run','ros_gz_bridge','parameter_bridge','/model/tf_demo_robot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V','/world/tf_demo_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock','--ros-args','-r','__node:=tf_montagem_bridge','-r','/model/tf_demo_robot/pose:=/tf_pratica/observed_poses','-r','/world/tf_demo_world/clock:=/clock'])
        experiment=start('experiment',['python3',str(attempt/'scripts/tf_experiment.py'),'--folder',str(capture)])
        code=experiment.wait(timeout=80)
        metadata['experiment_exit_code']=code
        if code==0:
            for file in capture.glob('*.json'):shutil.copy2(file,ROOT/'resultados'/file.name)
            for file in capture.glob('*.csv'):shutil.copy2(file,ROOT/'resultados'/file.name)
            (ROOT/'resultados/selected_run.json').write_text(json.dumps({'folder':str(attempt.relative_to(ROOT)),'captures':str(capture.relative_to(ROOT)),'sdf':str(world.relative_to(ROOT))},indent=2)+'\n')
    except Exception:metadata['exception']=traceback.format_exc();print(metadata['exception'],flush=True)
    finally:
        cleanup=[]
        for label,p in reversed(processes):
            row={'label':label,'pgid':p.pid,'initial_poll':p.poll()}
            try:os.killpg(p.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=3)
            time.sleep(.2)
            try:os.killpg(p.pid,signal.SIGKILL);row['group_killed']=True
            except ProcessLookupError:row['group_killed']=False
            row['exit_code']=p.returncode;cleanup.append(row)
        for h in logs:h.close()
        metadata.update(finished_utc=utc(),cleanup=cleanup,result_code=code)
        (attempt/'execution.json').write_text(json.dumps(metadata,indent=2)+'\n');print(json.dumps({'attempt':str(attempt),'code':code,'cleanup':cleanup},indent=2),flush=True)
    return code

if __name__=='__main__':raise SystemExit(main())
