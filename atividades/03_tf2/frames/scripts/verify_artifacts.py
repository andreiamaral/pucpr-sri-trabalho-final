#!/usr/bin/env python3
from pathlib import Path
import datetime as dt
import hashlib
import json
import subprocess

ROOT=Path(__file__).resolve().parents[1]
selected=json.loads((ROOT/'resultados/selected_run.json').read_text());attempt=ROOT/selected['folder'];capture=ROOT/selected['captures'];execution=json.loads((attempt/'execution.json').read_text())
groups={c['pgid'] for c in execution['cleanup']}
rows=subprocess.check_output(['ps','-eo','pid=,pgid=,stat=,comm='],text=True).splitlines()
remaining=[r.strip() for r in rows if int(r.split()[1]) in groups]
cleanup={'checked_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'owned_process_groups':sorted(groups),'remaining_processes':remaining,'clean':not remaining}
(ROOT/'resultados/process_cleanup.json').write_text(json.dumps(cleanup,indent=2)+'\n')
digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
checks=[{'name':'world_snapshot_hash','passed':digest(attempt/'tf_demo.sdf')==execution['world_sha256']}]
for name,value in execution['snapshot_hashes'].items():checks.append({'name':'script_snapshot_'+name,'passed':digest(attempt/'scripts'/name)==value})
for name in ['summary.json','poses_testadas.json','lookups.json','lookups.csv','late_static_subscriber.json']:
    checks.append({'name':'selected_result_copy_'+name,'passed':digest(capture/name)==digest(ROOT/'resultados'/name)})
hashes={str(p.relative_to(ROOT)):digest(p) for p in list(capture.glob('*'))+[attempt/'execution.json',attempt/'tf_demo.sdf']+list((attempt/'scripts').glob('*.py')) if p.is_file()}
manifest={'checked_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'checks':checks,'all_passed':all(c['passed'] for c in checks),'files_sha256':hashes,'versions':{'gazebo_sim':execution['gazebo_version'],'ros_packages':execution['packages']}}
(ROOT/'resultados/provenance_checks.json').write_text(json.dumps(manifest,indent=2)+'\n')
lookups=json.loads((capture/'lookups.json').read_text());summary=json.loads((capture/'summary.json').read_text())
statistics={'lookup_count':len(lookups),'max_translation_error_m':max(r['translation_error_m'] for r in lookups),'max_rotation_error_rad':max(r['rotation_error_rad'] for r in lookups),'raw_message_counts':{name:sum(1 for _ in (capture/name).open()) for name in ['observed_poses.jsonl','tf_messages.jsonl','tf_static_messages.jsonl','clock.jsonl']},'static_send_count':summary['static_send_count'],'dynamic_send_count':summary['dynamic_send_count']}
(ROOT/'resultados/capture_statistics.json').write_text(json.dumps(statistics,indent=2)+'\n')
print(json.dumps({'clean':cleanup['clean'],'provenance_checks_passed':manifest['all_passed'],'provenance_checks_count':len(checks),'statistics':statistics},indent=2))
