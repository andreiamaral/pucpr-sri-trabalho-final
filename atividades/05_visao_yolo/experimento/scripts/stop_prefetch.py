#!/usr/bin/env python3
"""Preserve and stop only this task's redundant pip-download prefetch child."""
import datetime as dt,json,os,signal,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PREFIX=Path('/home/andre/puc_simulators/a06_yolo_runtime_20261018')
def main():
    record=json.loads((ROOT/'resultados/setup_prefetch/execution.json').read_text());parent=record['pid'];matches=[]
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            ppid=int(next(line.split(':',1)[1] for line in (proc/'status').read_text().splitlines() if line.startswith('PPid:')))
            argv=[p.decode() for p in (proc/'cmdline').read_bytes().split(b'\0') if p]
        except (FileNotFoundError,ProcessLookupError,PermissionError,StopIteration):continue
        if ppid==parent and argv==record['command']:matches.append((int(proc.name),argv))
    if len(matches)!=1:raise RuntimeError(f'Expected one exact owned prefetch child, got {len(matches)}')
    pid,argv=matches[0];saved=[];out=PREFIX/'preserved_partials';out.mkdir(exist_ok=True)
    for p in (PREFIX/'tmp').rglob('torch-2.9.1+cu128-*.whl'):
        dest=out/(f'prefetch_{pid}_'+p.name)
        if dest.exists():raise FileExistsError(dest)
        os.link(p,dest);saved.append({'path':str(dest),'size_at_signal':p.stat().st_size})
    data={'utc':dt.datetime.now(dt.timezone.utc).isoformat(),'reason':'Redundant slow prefetch replaced by official ranged download; main pip installation remains untouched','parent_pid':parent,'signaled_pid':pid,'verified_command':argv,'preserved_partials':saved}
    os.kill(pid,signal.SIGTERM)
    for _ in range(100):
        if not Path(f'/proc/{pid}').exists():break
        time.sleep(.1)
    data['child_exited']=not Path(f'/proc/{pid}').exists()
    (ROOT/'resultados/setup_prefetch/controlled_stop.json').write_text(json.dumps(data,indent=2)+'\n');print(json.dumps(data,indent=2))
if __name__=='__main__':main()
