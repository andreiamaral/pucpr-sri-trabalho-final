#!/usr/bin/env python3
import datetime as dt
import hashlib
import json
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parents[1]
executions=[json.loads(p.read_text()) for p in (ROOT/'attempts').glob('*/*/execution.json')]
groups={c['pgid'] for run in executions for c in run['cleanup']}
processes=subprocess.check_output(['ps','-eo','pid=,pgid=,stat=,comm='],text=True).splitlines()
remaining=[s.strip() for s in processes if int(s.split()[1]) in groups]
cleanup={'checked_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'owned_process_groups':sorted(groups),'remaining_processes':remaining,'clean':not remaining,'scope':'Only process groups created with start_new_session=True for these recorded attempts.'}
(ROOT/'resultados/process_cleanup.json').write_text(json.dumps(cleanup,indent=2)+'\n')
versions={}
for name,argv in {
    'webots':['/home/andre/puc_simulators/webots/webots','--version'],
    'ros_packages':['dpkg-query','-W','ros-jazzy-webots-ros2-driver','ros-jazzy-webots-ros2-turtlebot','ros-jazzy-rclpy','ros-jazzy-sensor-msgs','ros-jazzy-geometry-msgs'],
    'python':['python3','--version'],'kernel':['uname','-a']}.items():
    result=subprocess.run(argv,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=15)
    versions[name]={'argv':argv,'returncode':result.returncode,'output':result.stdout.strip()}
versions['os_release']=Path('/etc/os-release').read_text()
versions['interface']='ROS LaserScan from stock webots_ros2_driver Ros2Lidar plugin; custom Twist-to-wheel Python interface; Supervisor ground truth only for evaluation/run duration/fault injection schedule.'
(ROOT/'resultados/environment.json').write_text(json.dumps(versions,indent=2)+'\n')
checks=[]
for file in (ROOT/'attempts').glob('*/snapshot_hashes.json'):
    expected=json.loads(file.read_text())
    for name,digest in expected.items():
        path=file.parent/'scripts'/name
        checks.append({'file':str(path.relative_to(ROOT)),'matches_executed_snapshot':hashlib.sha256(path.read_bytes()).hexdigest()==digest})
manifest=json.loads((ROOT/'assets/manifest.json').read_text())
for item in manifest:
    path=ROOT/item['path']
    checks.append({'file':item['path'],'matches_asset_manifest':hashlib.sha256(path.read_bytes()).hexdigest()==item['local_sha256']})
result={'all_passed':all(all(v for k,v in row.items() if k!='file') for row in checks),'checks':checks}
(ROOT/'resultados/provenance_checks.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({'processes_clean':cleanup['clean'],'provenance_checks':len(checks),'provenance_passed':result['all_passed'],'versions':versions['webots']},indent=2))
