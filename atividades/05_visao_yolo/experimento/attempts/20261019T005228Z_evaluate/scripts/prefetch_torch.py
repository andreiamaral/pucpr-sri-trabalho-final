#!/usr/bin/env python3
"""Download only the two pinned official PyTorch wheels into the task cache."""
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
    out=ROOT/'resultados/setup_prefetch';out.mkdir(exist_ok=False)
    command=[str(PREFIX/'venv/bin/python'),'-m','pip','download','--disable-pip-version-check','--no-deps','--index-url','https://download.pytorch.org/whl/cu128','--dest',str(PREFIX/'wheelhouse'),'torch==2.9.1+cu128','torchvision==0.24.1+cu128']
    env=os.environ.copy();env.update(PIP_CACHE_DIR=str(PREFIX/'pip_cache'),TMPDIR=str(PREFIX/'tmp'),PYTHONNOUSERSITE='1')
    record={'started_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'command':command,'operation':'Download only; no installation or interruption of original pip','pid':os.getpid()};start=time.perf_counter()
    (out/'execution.json').write_text(json.dumps(record,indent=2)+'\n')
    with (out/'download.log').open('w') as f:process=subprocess.run(command,env=env,stdout=f,stderr=subprocess.STDOUT)
    record.update(returncode=process.returncode,elapsed_s=time.perf_counter()-start,finished_utc=dt.datetime.now(dt.timezone.utc).isoformat(),wheels=[{'path':str(p),'size_bytes':p.stat().st_size,'sha256':sha(p)} for p in (PREFIX/'wheelhouse').glob('torch*.whl')])
    (out/'execution.json').write_text(json.dumps(record,indent=2)+'\n')
    print(json.dumps(record,indent=2));raise SystemExit(process.returncode)
if __name__=='__main__':main()
