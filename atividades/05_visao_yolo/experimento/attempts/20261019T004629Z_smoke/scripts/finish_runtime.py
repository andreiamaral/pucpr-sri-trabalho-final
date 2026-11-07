#!/usr/bin/env python3
"""Complete the isolated environment using two verified official local wheels."""
import argparse,datetime as dt,hashlib,json,os,re,shutil,subprocess,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PREFIX=Path('/home/andre/puc_simulators/a06_yolo_runtime_20261018')
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
    return h.hexdigest()
def main():
    p=argparse.ArgumentParser()
    for package in ['torch','torchvision']:
        p.add_argument('--'+package+'-wheel',type=Path,required=True);p.add_argument('--'+package+'-sha256',required=True)
    p.add_argument('--extra-wheel-manifest',type=Path,required=True)
    p.add_argument('--output-name',default='setup_finish')
    args=p.parse_args();wheels=[]
    if not re.fullmatch('setup_finish(?:_[a-z0-9]+)?',args.output_name):raise ValueError('Invalid output directory name')
    for package in ['torch','torchvision']:
        source=getattr(args,package+'_wheel');expected=getattr(args,package+'_sha256')
        if sha(source)!=expected:raise RuntimeError(f'{package} SHA256 mismatch')
        required=package+('-2.9.1+cu128-' if package=='torch' else '-0.24.1+cu128-')
        if not source.name.startswith(required) or 'cp312-cp312-manylinux_2_28_x86_64' not in source.name:raise RuntimeError('Wrong pinned platform/version')
        dest=PREFIX/'wheelhouse'/source.name
        if dest.exists():
            if sha(dest)!=expected:raise RuntimeError('Existing wheel differs')
        else:shutil.copy2(source,dest)
        wheels.append({'source':str(source),'local':str(dest),'sha256':expected})
    for item in json.loads(args.extra_wheel_manifest.read_text())['wheels']:
        source=Path(item['source']);expected=item['sha256'];dest=PREFIX/'wheelhouse'/source.name
        if sha(source)!=expected:raise RuntimeError('Extra wheel SHA256 mismatch')
        if not source.name.endswith('.whl'):raise RuntimeError('Extra artifact is not a wheel')
        if dest.exists():
            if sha(dest)!=expected:raise RuntimeError('Existing extra wheel differs')
        else:shutil.copy2(source,dest)
        wheels.append({'source':str(source),'local':str(dest),'sha256':expected})
    out=ROOT/'resultados'/args.output_name;out.mkdir(exist_ok=False);python=str(PREFIX/'venv/bin/python')
    env=os.environ.copy();env.update(PIP_CACHE_DIR=str(PREFIX/'pip_cache'),TMPDIR=str(PREFIX/'tmp'),PYTHONNOUSERSITE='1',YOLO_CONFIG_DIR=str(PREFIX/'ultralytics_config'))
    commands=[
      [python,'-m','pip','install','--disable-pip-version-check','--no-index','--find-links',str(PREFIX/'wheelhouse'),'--report',str(out/'offline_install_report.json'),'torch==2.9.1+cu128','torchvision==0.24.1+cu128','ultralytics==8.3.221','numpy==1.26.4','opencv-python==4.11.0.86'],
      [python,str(ROOT/'scripts/probe_runtime.py'),'--label','isolated_wsl_cuda','--out',str(ROOT/'resultados/environment_ready.json')],
      [python,'-m','pip','check']]
    record={'started_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'wheels':wheels,'commands':[]}
    for index,command in enumerate(commands):
        start=time.perf_counter();print(f'Finish step {index+1}/{len(commands)}',flush=True)
        with (out/f'step_{index+1:02d}.log').open('w') as handle:process=subprocess.run(command,env=env,stdout=handle,stderr=subprocess.STDOUT)
        record['commands'].append({'command':command,'returncode':process.returncode,'elapsed_s':time.perf_counter()-start});(out/'execution.json').write_text(json.dumps(record,indent=2)+'\n')
        if process.returncode:raise RuntimeError(f'Step {index+1} failed; inspect preserved log')
    (ROOT/'resultados/runtime_requirements_lock.txt').write_text(subprocess.check_output([python,'-m','pip','freeze','--all'],env=env,text=True));print('Isolated runtime ready',flush=True)
if __name__=='__main__':main()
