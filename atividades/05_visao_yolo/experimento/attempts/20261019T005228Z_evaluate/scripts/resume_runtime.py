#!/usr/bin/env python3
"""Resume only this experiment's isolated pip install using verified public wheels."""
import argparse,datetime as dt,hashlib,json,os,shutil,signal,subprocess,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PREFIX=Path('/home/andre/puc_simulators/a06_yolo_runtime_20261018')
NCCL_SHA='ad730cf15cb5d25fe849c6e6ca9eb5b76db16a80f13f425ac68d8e2e55624457'

def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(4*1024*1024),b''):h.update(chunk)
    return h.hexdigest()

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--nccl-wheel',type=Path,required=True);parser.add_argument('--pip-pid',type=int,required=True);parser.add_argument('--dependencies-only',action='store_true');args=parser.parse_args()
    if sha(args.nccl_wheel)!=NCCL_SHA:raise RuntimeError('NCCL differs from official PyPI SHA256')
    proc=Path(f'/proc/{args.pip_pid}');command=(proc/'cmdline').read_bytes().split(b'\0');decoded=[part.decode() for part in command if part]
    if decoded[:4]!=[str(PREFIX/'venv/bin/python'),'-m','pip','install'] or str(ROOT/'resultados/setup/torch_install_report.json') not in decoded:raise RuntimeError('Refusing to signal a process not matching this task pip command')
    partials=PREFIX/'preserved_partials';partials.mkdir(exist_ok=True);partial_links=[]
    for path in (PREFIX/'tmp').rglob('*nccl*.whl'):
        destination=partials/(str(args.pip_pid)+'_'+path.name)
        if not destination.exists():os.link(path,destination)
        partial_links.append(destination)
    wheelhouse=PREFIX/'wheelhouse';destination=wheelhouse/args.nccl_wheel.name
    if destination.exists():raise FileExistsError(destination)
    shutil.copy2(args.nccl_wheel,destination)
    if sha(destination)!=NCCL_SHA:raise RuntimeError('Copied NCCL differs')
    os.kill(args.pip_pid,signal.SIGTERM)
    for _ in range(100):
        if not proc.exists():break
        time.sleep(.1)
    if proc.exists():raise RuntimeError('Original pip did not exit; not starting another install')
    time.sleep(1)
    history=ROOT/'resultados/setup_attempt1_preserved';shutil.copytree(ROOT/'resultados/setup',history)
    logdir=ROOT/'resultados/setup_resume';logdir.mkdir(exist_ok=False)
    record={'started_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'stopped_owned_pip_pid':args.pip_pid,'verified_original_command':decoded,'nccl_input':str(args.nccl_wheel),'nccl_sha256':NCCL_SHA,'preserved_partial_files':[{'path':str(path),'size_bytes':path.stat().st_size,'sha256':sha(path)} for path in partial_links],'commands':[]}
    python=str(PREFIX/'venv/bin/python');env=os.environ.copy();env.update(PIP_CACHE_DIR=str(PREFIX/'pip_cache'),TMPDIR=str(PREFIX/'tmp'),PYTHONNOUSERSITE='1',YOLO_CONFIG_DIR=str(PREFIX/'ultralytics_config'))
    commands=[
      [python,'-m','pip','install','--disable-pip-version-check','--index-url','https://pypi.org/simple','--report',str(logdir/'preserved_wheels_install_report.json'),*[str(path) for path in sorted(wheelhouse.glob('*.whl'))],'nvidia-nvshmem-cu12==3.3.20','nvidia-nvtx-cu12==12.8.90','nvidia-nvjitlink-cu12==12.8.93','nvidia-cufile-cu12==1.13.1.3','triton==3.5.1','sympy>=1.13.3','networkx>=2.5.1','fsspec>=0.8.5'],
      [python,'-m','pip','install','--disable-pip-version-check','--index-url','https://download.pytorch.org/whl/cu128','--find-links',str(wheelhouse),'--report',str(logdir/'torch_install_report.json'),'torch==2.9.1+cu128','torchvision==0.24.1+cu128'],
      [python,'-m','pip','install','--disable-pip-version-check','--index-url','https://pypi.org/simple','--report',str(logdir/'ultralytics_install_report.json'),'ultralytics==8.3.221','numpy==1.26.4','opencv-python==4.11.0.86'],
      [python,str(ROOT/'scripts/probe_runtime.py'),'--label','isolated_wsl_cuda','--out',str(ROOT/'resultados/environment_ready.json')],
      [python,'-m','pip','check']]
    if args.dependencies_only:commands=commands[:1]
    record['dependencies_only']=args.dependencies_only
    for index,argv in enumerate(commands):
        start=time.perf_counter();print(f'Resume step {index+1}/{len(commands)}',flush=True)
        with (logdir/f'step_{index+1:02d}.log').open('w') as handle:process=subprocess.run(argv,env=env,stdout=handle,stderr=subprocess.STDOUT)
        record['commands'].append({'argv':argv,'returncode':process.returncode,'elapsed_s':time.perf_counter()-start});(logdir/'execution.json').write_text(json.dumps(record,indent=2)+'\n')
        if process.returncode:raise RuntimeError(f'Resume step {index+1} failed; preserved log')
    if args.dependencies_only:print('GPU dependencies prepared; Torch/Torchvision and Ultralytics completion still required',flush=True)
    else:
        (ROOT/'resultados/runtime_requirements_lock.txt').write_text(subprocess.check_output([python,'-m','pip','freeze','--all'],env=env,text=True))
        print('Isolated runtime ready',flush=True)

if __name__=='__main__':main()
