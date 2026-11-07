#!/usr/bin/env python3
"""Convert verified download evidence into an explicit WSL offline wheel list."""
import argparse,datetime as dt,hashlib,json
from pathlib import Path,PureWindowsPath
ROOT=Path(__file__).resolve().parents[1]
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
    return h.hexdigest()
def main():
    p=argparse.ArgumentParser();p.add_argument('--evidence',type=Path,action='append',required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--require-count',type=int,required=True);args=p.parse_args()
    if args.out.exists():raise FileExistsError('Preserve prior manifest')
    wheels={};sources=[];skipped=[]
    for evidence in args.evidence:
        obj=json.loads(evidence.read_text());sources.append({'path':str(evidence),'sha256':sha(evidence)})
        rows=list(obj['packages'].values()) if 'packages' in obj else obj['wheels'] if 'wheels' in obj else [obj]
        for row in rows:
            if not row.get('verified'):
                skipped.append({'evidence':str(evidence),'name':row.get('name'),'reason':'not verified; excluded from installation manifest'});continue
            source=Path(row['path']);expected=row.get('expected_sha256') or row.get('wheel_metadata',{}).get('digests',{}).get('sha256')
            if expected is None:raise RuntimeError(f'No official expected SHA in {evidence}')
            digest=sha(source)
            if digest!=expected or row.get('sha256',digest)!=digest:raise RuntimeError('Verified artifact no longer matches official SHA')
            parsed=PureWindowsPath(source)
            if parsed.drive.upper()!='C:':raise RuntimeError('Expected task workspace drive C:')
            linux='/mnt/c/'+'/'.join(parsed.parts[1:]);item={'source':linux,'windows_source':str(source),'sha256':digest,'size_bytes':source.stat().st_size,'evidence':str(evidence)}
            if source.name in wheels and wheels[source.name]['sha256']!=digest:raise RuntimeError('Conflicting wheel hashes')
            wheels[source.name]=item
    if len(wheels)!=args.require_count:raise RuntimeError(f'Expected {args.require_count} verified wheels, got {len(wheels)}')
    args.out.write_text(json.dumps({'created_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'wheels':list(wheels.values()),'source_evidence':sources,'skipped_unverified_records':skipped},indent=2)+'\n');print(f'{len(wheels)} wheels verified and listed')
if __name__=='__main__':main()
