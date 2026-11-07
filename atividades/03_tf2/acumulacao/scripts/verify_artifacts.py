#!/usr/bin/env python3
"""Read-only validation of selected execution, plus a separate evidence manifest."""
import datetime as dt
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def lines(path):return [json.loads(line) for line in path.read_text().splitlines() if line]
def ns(stamp):return stamp['sec']*1000000000+stamp['nanosec']

def main():
    out=ROOT/'resultados';selected=json.loads((out/'selected_run.json').read_text());run=ROOT/selected['folder'];execution=json.loads((run/'execution.json').read_text())
    checks=[]
    def check(name,value):checks.append({'name':name,'passed':bool(value)})
    assets=[]
    for item in json.loads((ROOT/'assets/manifest.json').read_text()):
        path=ROOT/item['path'];source=Path(str(path)+'.source')
        row={'path':item['path'],'local_match':digest(path)==item['local_sha256'],'source_match':source.exists() and digest(source)==item['source_sha256']}
        assets.append(row)
    check('all_asset_local_hashes_match',all(a['local_match'] for a in assets))
    check('all_asset_original_hashes_match',all(a['source_match'] for a in assets))
    snapshots=[]
    for name,sha in execution['snapshot_hashes'].items():
        snapshots.append({'name':name,'snapshot_sha256':digest(run/'scripts'/name),'recorded_sha256':sha,'current_source_matches_snapshot':digest(ROOT/'scripts'/name)==sha})
    check('executed_snapshots_match_run_manifest',all(s['snapshot_sha256']==s['recorded_sha256'] for s in snapshots))
    check('executed_sources_not_changed_after_run',all(s['current_source_matches_snapshot'] for s in snapshots))
    check('world_hash_matches_execution',digest(run/'scenario.wbt')==execution['world_sha256'])
    source=json.loads((ROOT/'assets/odometry_parameter_source.json').read_text())
    check('official_calibration_source_hash',digest(ROOT/'assets/ros2control_source.yml')==source['sha256'])
    copies=['mapping_summary.json','sensor_config.json','odom_origin.json','geometry.json','points_odom.csv','coverage.csv']
    check('selected_result_copies_equal_frozen_raw',all(digest(out/name)==digest(run/name) for name in copies))
    counts={path.name:sum(1 for line in path.open() if line.strip()) for path in run.glob('*.jsonl')}
    mapper_scans=lines(run/'scans.jsonl');controller_scans=lines(run/'controller/scans.jsonl')
    windows={label:{'count':len(rows),'first_stamp_ns':ns(rows[0]['header']['stamp']),'last_stamp_ns':ns(rows[-1]['header']['stamp'])} for label,rows in [('mapper',mapper_scans),('controller',controller_scans)]}
    check('controller_scans_are_prefix_of_mapper',all(a['header']==b['header'] and a['ranges']==b['ranges'] for a,b in zip(controller_scans,mapper_scans)))
    clock_stamps={ns(row['clock']) for row in lines(run/'clock.jsonl')}
    odom_stamps={ns(row['header']['stamp']) for row in lines(run/'odom.jsonl')}
    tf_stamps={ns(t['header']['stamp']) for row in lines(run/'tf.jsonl') for t in row['transforms']}
    scan_stamps={ns(row['header']['stamp']) for row in mapper_scans}
    check('clock_present_at_every_scan',scan_stamps<=clock_stamps)
    check('odom_present_at_every_scan',scan_stamps<=odom_stamps)
    check('dynamic_tf_present_at_every_scan',scan_stamps<=tf_stamps)
    cleanup={'checked_at_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'recorded_groups':[r['pgid'] for r in execution['cleanup']],'operation':'Read ps, no kill performed by this verifier.'}
    if platform.system()=='Linux':
        own_groups=set(cleanup['recorded_groups']);raw=subprocess.check_output(['ps','-eo','pid=,pgid=,stat=,comm='],text=True)
        cleanup['remaining_processes']=[]
        for row in raw.splitlines():
            fields=row.strip().split(maxsplit=3)
            if len(fields)==4 and int(fields[1]) in own_groups:
                cleanup['remaining_processes'].append({'pid':int(fields[0]),'pgid':int(fields[1]),'state':fields[2],'comm':fields[3]})
        cleanup['all_recorded_groups_absent']=not cleanup['remaining_processes'];check('all_owned_process_groups_absent',cleanup['all_recorded_groups_absent'])
        cleanup['operating_system']=Path('/etc/os-release').read_text()
    else:cleanup['all_recorded_groups_absent']=None
    (out/'process_cleanup.json').write_text(json.dumps(cleanup,indent=2)+'\n')
    files=[]
    for path in sorted(run.rglob('*')):
        if path.is_file():files.append({'path':str(path.relative_to(ROOT)).replace('\\','/'),'size_bytes':path.stat().st_size,'sha256':digest(path)})
    result={'all_passed':all(c['passed'] for c in checks),'checks':checks,'selected_run':selected,'python_verifier':sys.version,'assets':assets,'snapshots':snapshots,'raw_line_counts':counts,'scan_capture_windows':windows,'clock_stamps':len(clock_stamps),'odom_stamps':len(odom_stamps),'dynamic_tf_stamps':len(tf_stamps),'execution_versions':{'webots':execution['webots_version'],'packages':execution['packages']},'frozen_run_files':files}
    (out/'artifact_verification.json').write_text(json.dumps(result,indent=2)+'\n')
    (out/'provenance_checks.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'all_passed':result['all_passed'],'checks':checks,'raw_line_counts':counts,'scan_capture_windows':windows,'cleanup':cleanup},indent=2))
    return 0 if result['all_passed'] else 1

if __name__=='__main__':raise SystemExit(main())
