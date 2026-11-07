#!/usr/bin/env python3
import datetime as dt,hashlib,json,platform,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def main():
    out=ROOT/'resultados';selected=json.loads((out/'selected_runs.json').read_text());checks=[];manifest=[];groups=[];core_hashes={};versions={}
    def check(name,value,details=None):checks.append({'name':name,'passed':bool(value),'details':details})
    assets=json.loads((ROOT/'assets/manifest.json').read_text())
    check('all_local_assets_preserved',all(sha(ROOT/item['path'])==item['local_sha256'] for item in assets))
    check('all_original_assets_preserved',all(sha(Path(str(ROOT/item['path'])+'.source'))==item['source_sha256'] for item in assets))
    calibration=json.loads((ROOT/'assets/odometry_parameter_source.json').read_text())
    check('official_odometry_yaml_hash',sha(ROOT/'assets/ros2control_source.yml')==calibration['sha256'])
    derivation=json.loads((ROOT/'assets/derivation.json').read_text())
    check('prior_pid_sources_unchanged',all(sha(ROOT.parent/'pid_turtlebot3_2026-10-18/scripts'/name)==item['sha256'] for name,item in derivation['sources'].items()))
    check('all_six_scenarios_present',set(selected)=={'straight','diagonal','behind','odom_loss','short_timeout','nan_input'})
    protocol=json.loads((out/'predeclared_protocol.json').read_text());declared=dt.datetime.fromisoformat(protocol['declared_utc'])
    for name,relative in selected.items():
        run=ROOT/relative;execution=json.loads((run/'execution.json').read_text());cfg=json.loads((run/'scenario.json').read_text())
        check(name+'_execution_successful',execution['result_code']==0)
        check(name+'_protocol_precedes_run',declared<=dt.datetime.fromisoformat(execution['started_utc']))
        check(name+'_world_and_configuration_hashes',sha(run/'scenario.wbt')==execution['world_sha256'] and sha(run/'scenario.json')==execution['scenario_sha256'])
        check(name+'_snapshots_match',all(sha(run/'scripts'/filename)==expected for filename,expected in execution['snapshot_hashes'].items()))
        check(name+'_core_source_unchanged',all(sha(ROOT/'scripts'/filename)==execution['snapshot_hashes'][filename] for filename in ['fuzzy_controller.py','fuzzy_odom_driver.py','run_fuzzy.py','fuzzy_engine.py']))
        check(name+'_predeclared_memberships_and_limits',all(cfg[k]==v for k,v in protocol['base'].items() if k not in protocol['scenarios'][name]))
        core_hashes[name]={filename:execution['snapshot_hashes'][filename] for filename in ['fuzzy_controller.py','fuzzy_odom_driver.py','run_fuzzy.py','fuzzy_engine.py']}
        groups.extend(row['pgid'] for row in execution['cleanup']);versions[name]={'webots':execution['webots_version'],'packages':execution['packages']}
        for path in sorted(run.rglob('*')):
            if path.is_file():manifest.append({'path':str(path.relative_to(ROOT)).replace('\\','/'),'size_bytes':path.stat().st_size,'sha256':sha(path)})
    check('same_executed_core_in_all_scenarios',len({json.dumps(v,sort_keys=True) for v in core_hashes.values()})==1)
    cleanup={'checked_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'recorded_groups':groups,'operation':'Read-only ps verification; no signals sent by verifier.'}
    if platform.system()=='Linux':
        records=[]
        for line in subprocess.check_output(['ps','-eo','pid=,pgid=,stat=,comm='],text=True).splitlines():
            fields=line.strip().split(maxsplit=3)
            if len(fields)==4 and int(fields[1]) in groups:records.append({'pid':int(fields[0]),'pgid':int(fields[1]),'state':fields[2],'command':fields[3]})
        cleanup['remaining_processes']=records;cleanup['all_recorded_groups_absent']=not records;cleanup['operating_system']=Path('/etc/os-release').read_text();check('all_owned_process_groups_absent',not records)
    else:cleanup['all_recorded_groups_absent']=None
    (out/'process_cleanup.json').write_text(json.dumps(cleanup,indent=2)+'\n')
    result={'all_passed':all(c['passed'] for c in checks),'checks':checks,'selected_runs':selected,'executed_core_hashes':core_hashes,'versions':versions,'verifier_python':sys.version,'asset_count':len(assets),'frozen_attempt_files':manifest}
    (out/'provenance_checks.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'all_passed':result['all_passed'],'checks':len(checks),'failures':[c for c in checks if not c['passed']],'frozen_files':len(manifest),'cleanup':cleanup},indent=2))
    return 0 if result['all_passed'] else 1
if __name__=='__main__':raise SystemExit(main())

