#!/usr/bin/env python3
"""Create an isolated Linux runtime; never installs into the system interpreter."""
import datetime as dt,json,os,subprocess,sys,time
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
PREFIX=Path('/home/andre/puc_simulators/a06_yolo_runtime_20261018')

def main():
    if sys.platform!='linux':raise RuntimeError('Run with WSL Ubuntu-24.04 Python')
    PREFIX.mkdir(parents=True,exist_ok=True);venv=PREFIX/'venv';logdir=ROOT/'resultados/setup';logdir.mkdir(parents=True,exist_ok=True)
    if not (venv/'bin/python').exists():subprocess.run([sys.executable,'-m','venv','--system-site-packages',str(venv)],check=True)
    python=str(venv/'bin/python');env=os.environ.copy();env.update(PIP_CACHE_DIR=str(PREFIX/'pip_cache'),TMPDIR=str(PREFIX/'tmp'),PYTHONNOUSERSITE='1',YOLO_CONFIG_DIR=str(PREFIX/'ultralytics_config'))
    Path(env['TMPDIR']).mkdir(exist_ok=True)
    commands=[
      [python,'-m','pip','install','--disable-pip-version-check','--report',str(logdir/'torch_install_report.json'),'torch==2.9.1','torchvision==0.24.1','--index-url','https://download.pytorch.org/whl/cu128'],
      [python,'-m','pip','install','--disable-pip-version-check','--report',str(logdir/'ultralytics_install_report.json'),'ultralytics==8.3.221','numpy==1.26.4','opencv-python==4.11.0.86'],
      [python,str(ROOT/'scripts/probe_runtime.py'),'--label','isolated_wsl_cuda','--out',str(ROOT/'resultados/environment_ready.json')],
      [python,'-m','pip','check']]
    records=[]
    for index,command in enumerate(commands):
        start=time.time();record={'command':command,'started_utc':dt.datetime.now(dt.timezone.utc).isoformat()};print(f'Runtime step {index+1}/{len(commands)}: {command[2:6]}',flush=True)
        with (logdir/f'step_{index+1:02d}.log').open('w') as handle:process=subprocess.run(command,stdout=handle,stderr=subprocess.STDOUT,env=env)
        record.update(returncode=process.returncode,elapsed_s=time.time()-start);records.append(record)
        (logdir/'execution.json').write_text(json.dumps({'prefix':str(PREFIX),'venv':str(venv),'commands':records},indent=2)+'\n')
        if process.returncode:raise RuntimeError(f'Step {index+1} failed; inspect its log')
    frozen=subprocess.check_output([python,'-m','pip','freeze','--all'],text=True,env=env);(ROOT/'resultados/runtime_requirements_lock.txt').write_text(frozen)
    print(json.dumps({'success':True,'venv':str(venv),'elapsed_s':sum(r['elapsed_s'] for r in records)},indent=2))

if __name__=='__main__':main()
