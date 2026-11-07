"""Executa e encerra somente os grupos de processos criados por esta missão."""
from pathlib import Path
import argparse
import datetime as dt
import hashlib
import json
import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args()
    out = REPO/'evidencias/nav2'/dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out.mkdir(parents=True)
    env = os.environ.copy()
    share = Path(get_package_share_directory('turtlebot3_gazebo'))
    env.update(ROS_DOMAIN_ID='216',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',TURTLEBOT3_MODEL='burger',
               GZ_PARTITION='sri_final_'+str(os.getpid()),GZ_IP='127.0.0.1',LIBGL_ALWAYS_SOFTWARE='1',
               GZ_SIM_RESOURCE_PATH=str(share/'models')+os.pathsep+env.get('GZ_SIM_RESOURCE_PATH',''),
               ROS_LOG_DIR=str(out/'ros_logs'))
    owned, handles = [], []
    report = {'started_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'commands':[],
              'config_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (ROOT/'config').iterdir() if p.is_file()}}

    def start(label, argv):
        handle = (out/(label+'.log')).open('w')
        handles.append(handle)
        proc = subprocess.Popen(argv,env=env,cwd=ROOT,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
        owned.append((label,proc))
        report['commands'].append({'label':label,'argv':argv,'pid':proc.pid})
        return proc

    code = 1
    try:
        cmd = ['gz','sim','-r',str(ROOT/'config/world.sdf')]
        if not args.gui:
            cmd = ['xvfb-run','-a',*cmd[:3],'-s',*cmd[3:]]
        start('gazebo',cmd)
        start('bridge',['ros2','run','ros_gz_bridge','parameter_bridge','--ros-args','-p','config_file:='+str(ROOT/'config/bridge.yaml')])
        start('robot_state',['ros2','run','robot_state_publisher','robot_state_publisher','--ros-args','--params-file',str(ROOT/'config/robot_state.yaml')])
        time.sleep(3)
        start('nav2',['ros2','launch','nav2_bringup','bringup_launch.py','use_sim_time:=true',
                      'map:='+str(ROOT/'config/map.yaml'),'params_file:='+str(ROOT/'config/nav2_params.yaml'),
                      'autostart:=true','use_composition:=False'])
        time.sleep(4)
        mission = start('mission',['ros2','run','sri_nav2_mission','mission','--config',str(ROOT/'config/mission.yaml'),'--out',str(out)])
        code = mission.wait(timeout=900)
        report['mission_exit_code'] = code
    except Exception as e:
        report['exception'] = repr(e)
    finally:
        cleanup = []
        for label, proc in reversed(owned):
            try:
                os.killpg(proc.pid,signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL)
                proc.wait(timeout=5)
            try:
                os.killpg(proc.pid,0)
                absent = False
            except ProcessLookupError:
                absent = True
            cleanup.append({'label':label,'exit_code':proc.returncode,'process_group_absent':absent})
        report['cleanup'] = cleanup
        report['finished_utc'] = dt.datetime.now(dt.timezone.utc).isoformat()
        (out/'execution.json').write_text(json.dumps(report,indent=2)+'\n')
        for h in handles:
            h.close()
    print(json.dumps({'output':str(out),'mission_exit_code':code},indent=2))
    return code


if __name__ == '__main__':
    raise SystemExit(main())
