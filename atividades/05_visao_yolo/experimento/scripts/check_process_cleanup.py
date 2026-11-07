#!/usr/bin/env python3
"""Read-only check that this executor's WSL setup/model processes have exited."""
import datetime as dt,json,os
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
OWNED_SCRIPTS={'setup_runtime.py','resume_runtime.py','finish_runtime.py','install_preserved_gpu.py','prefetch_torch.py','run_detection.py'}
def main():
    active=[];arguments={}
    for proc in Path('/proc').glob('[0-9]*'):
        try:argv=[part.decode(errors='replace') for part in (proc/'cmdline').read_bytes().split(b'\0') if part]
        except (FileNotFoundError,ProcessLookupError,PermissionError):continue
        arguments[int(proc.name)]=argv
        for name in OWNED_SCRIPTS:
            if str(ROOT/'scripts'/name) in argv:active.append({'pid':int(proc.name),'script':name,'command':argv})
    runs=[]
    for path in sorted((ROOT/'attempts').glob('*/execution.json')):
        record=json.loads(path.read_text());pid=record['pid'];argv=arguments.get(pid,[])
        runs.append({'attempt':path.parent.name,'recorded_pid':pid,'status':record['status'],'same_owned_process_alive':str(ROOT/'scripts/run_detection.py') in argv,'pid_currently_exists':pid in arguments})
    result={'checked_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'method':'Read /proc cmdline; match exact task script arguments, not process names. No process was killed by this check.','no_owned_processes_remaining':not active,'active_owned_processes':active,'attempt_processes':runs,'scope':'Executor WSL model/setup processes only. Download process exit codes are preserved in setup logs; root checks its ROS replay processes separately.'}
    (ROOT/'resultados/process_cleanup.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));raise SystemExit(bool(active))
if __name__=='__main__':main()
