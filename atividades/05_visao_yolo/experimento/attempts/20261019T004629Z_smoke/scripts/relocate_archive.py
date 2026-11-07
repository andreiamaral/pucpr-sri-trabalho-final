#!/usr/bin/env python3
"""Relocation canceled: preserve the original ZIP and record packaging exclusion."""
import datetime as dt,hashlib,json,shutil,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
    return h.hexdigest()

def main():
    source=(ROOT/'datasets/construction-ppe.zip').resolve()
    if not source.is_relative_to(ROOT.resolve()):raise RuntimeError('Unexpected archive path')
    manifest=json.loads((ROOT/'resultados/download_manifest.json').read_text());expected=next(row for row in manifest if row['kind']=='dataset')['sha256']
    if sha(source)!=expected:raise RuntimeError('Source archive hash differs')
    result={'checked_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'original_download_path':source.relative_to(ROOT).as_posix(),'current_archive_path':str(source),'sha256':expected,'size_bytes':source.stat().st_size,'operation':'Original ZIP preserved without moving or deleting; excluded only from portable synchronization to avoid duplication. Proposed relocation was not executed after automatic approval review rejected removal.','portable_dataset':'datasets/original','exclude_from_portable_copy':['datasets/construction-ppe.zip']}
    (ROOT/'resultados/archive_location.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
