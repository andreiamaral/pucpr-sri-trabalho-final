#!/usr/bin/env python3
"""Separate inherited system pip-check issues from the detector's dependency graph."""
import datetime as dt,importlib.metadata as md,json,os,subprocess,sys
from pathlib import Path
from packaging.requirements import Requirement
from packaging.utils import canonicalize_name
ROOT=Path(__file__).resolve().parents[1]
def main():
    roots=['torch','torchvision','ultralytics','numpy','opencv-python'];pending=list(roots);visited=set();checks=[];errors=[]
    while pending:
        name=pending.pop();key=canonicalize_name(name)
        if key in visited:continue
        visited.add(key);distribution=md.distribution(name)
        for raw in distribution.requires or []:
            requirement=Requirement(raw)
            if requirement.marker is not None and not requirement.marker.evaluate({'extra':''}):continue
            try:installed=md.version(requirement.name);passed=not requirement.specifier or installed in requirement.specifier
            except md.PackageNotFoundError:installed=None;passed=False
            item={'parent':name,'requirement':raw,'installed':installed,'passed':passed};checks.append(item)
            if not passed:errors.append(item)
            else:pending.append(requirement.name)
    env=os.environ.copy();env.pop('PYTHONPATH',None)
    baseline=subprocess.run(['/usr/bin/python3','-m','pip','check'],capture_output=True,text=True,env=env)
    current=subprocess.run([sys.executable,'-m','pip','check'],capture_output=True,text=True)
    before=sorted(set(baseline.stdout.strip().splitlines()));after=sorted(set(current.stdout.strip().splitlines()));new=sorted(set(after)-set(before))
    result={'utc':dt.datetime.now(dt.timezone.utc).isoformat(),'roots':roots,'visited_packages':sorted(visited),'dependency_checks':checks,'errors':errors,'core_dependencies_pass':not errors,'system_pip_check':{'returncode':baseline.returncode,'stdout_lines':before,'stderr':baseline.stderr},'venv_pip_check':{'returncode':current.returncode,'stdout_lines':after,'stderr':current.stderr},'new_pip_check_messages':new,'interpretation':'Inherited system-site packages are visible for ROS interoperability; unrelated system warnings are preserved, not repaired by installing unrelated packages.'}
    (ROOT/'resultados/runtime_dependency_validation.json').write_text(json.dumps(result,indent=2)+'\n')
    (ROOT/'resultados/runtime_requirements_lock.txt').write_text(subprocess.check_output([sys.executable,'-m','pip','freeze','--all'],text=True))
    print(json.dumps({'core_dependencies_pass':not errors,'checked_edges':len(checks),'visited_packages':len(visited),'new_pip_check_messages':new},indent=2))
    if errors or new:raise SystemExit(1)
if __name__=='__main__':main()
