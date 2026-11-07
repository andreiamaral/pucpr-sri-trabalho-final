#!/usr/bin/env python3
"""Install the already downloaded GPU wheels offline in the isolated venv."""
import datetime as dt,hashlib,json,os,subprocess,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PREFIX=Path('/home/andre/puc_simulators/a06_yolo_runtime_20261018')
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
    return h.hexdigest()
def main():
    initial=json.loads((ROOT/'resultados/wheelhouse_preservation.json').read_text())['wheels']
    files=[]
    for item in initial:
        path=Path(item['preserved_path'])
        if sha(path)!=item['sha256']:raise RuntimeError('Preserved wheel hash changed')
        files.append(path)
    nccl=PREFIX/'wheelhouse/nvidia_nccl_cu12-2.27.5-py3-none-manylinux2014_x86_64.manylinux_2_17_x86_64.whl'
    if sha(nccl)!='ad730cf15cb5d25fe849c6e6ca9eb5b76db16a80f13f425ac68d8e2e55624457':raise RuntimeError('NCCL hash changed')
    files.append(nccl);out=ROOT/'resultados/setup_offline_gpu';out.mkdir(exist_ok=False)
    command=[str(PREFIX/'venv/bin/python'),'-m','pip','install','--disable-pip-version-check','--no-index','--no-deps','--report',str(out/'install_report.json'),*[str(path) for path in files]]
    env=os.environ.copy();env.update(PIP_CACHE_DIR=str(PREFIX/'pip_cache'),TMPDIR=str(PREFIX/'tmp'),PYTHONNOUSERSITE='1')
    record={'started_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'command':command,'note':'Partial environment preparation only; remaining GPU/Python dependencies and Torch are installed later','wheels':[{'path':str(path),'sha256':sha(path)} for path in files]};start=time.perf_counter()
    (out/'execution.json').write_text(json.dumps(record,indent=2)+'\n')
    with (out/'install.log').open('w') as f:process=subprocess.run(command,env=env,stdout=f,stderr=subprocess.STDOUT)
    record.update(returncode=process.returncode,elapsed_s=time.perf_counter()-start,finished_utc=dt.datetime.now(dt.timezone.utc).isoformat());(out/'execution.json').write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record,indent=2));raise SystemExit(process.returncode)
if __name__=='__main__':main()
