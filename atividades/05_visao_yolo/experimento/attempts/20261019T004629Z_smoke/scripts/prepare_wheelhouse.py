#!/usr/bin/env python3
"""Preserve complete wheels from this task's active pip download, never partials."""
import datetime as dt,hashlib,json,os,zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PREFIX=Path('/home/andre/puc_simulators/a06_yolo_runtime_20261018')

def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(4*1024*1024),b''):h.update(chunk)
    return h.hexdigest()

def main():
    wheelhouse=PREFIX/'wheelhouse';wheelhouse.mkdir(exist_ok=True);rows=[];partial=[]
    for path in sorted((PREFIX/'tmp').rglob('*.whl')):
        if not zipfile.is_zipfile(path):partial.append({'path':str(path),'size_bytes':path.stat().st_size});continue
        destination=wheelhouse/path.name
        if destination.exists():
            if sha(destination)!=sha(path):raise RuntimeError('Wheel filename collision')
        else:os.link(path,destination)
        rows.append({'source':str(path),'preserved_path':str(destination),'size_bytes':destination.stat().st_size,'sha256':sha(destination)})
    result={'created_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'operation':'Hard-links to complete ZIP-format wheels downloaded by this task; no processes stopped, no original removed','wheels':rows,'partials_not_selected':partial}
    (ROOT/'resultados/wheelhouse_preservation.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({'complete_wheels':len(rows),'preserved_bytes':sum(row['size_bytes'] for row in rows),'partial_files':partial},indent=2))

if __name__=='__main__':main()
