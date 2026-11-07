#!/usr/bin/env python3
"""Fetch public official assets and safely extract into a new dataset directory."""
import datetime as dt,hashlib,json,shutil,stat,time,urllib.request,zipfile
from pathlib import Path,PurePosixPath

ROOT=Path(__file__).resolve().parents[1]
ASSETS=[
 ('dataset','https://github.com/ultralytics/assets/releases/download/v0.0.0/construction-ppe.zip','datasets/construction-ppe.zip'),
 ('pretrained_model','https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo12n.pt','models/yolo12n.pt'),
 ('dataset_yaml','https://raw.githubusercontent.com/ultralytics/ultralytics/v8.3.221/ultralytics/cfg/datasets/construction-ppe.yaml','datasets/construction-ppe.official.yaml'),
 ('dataset_documentation','https://docs.ultralytics.com/datasets/detect/construction-ppe/','datasets/source_documentation.html'),
 ('model_documentation','https://docs.ultralytics.com/models/yolo12/','models/source_documentation.html')]

def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as handle:
        for chunk in iter(lambda:handle.read(4*1024*1024),b''):digest.update(chunk)
    return digest.hexdigest()

def main():
    records=[];out=ROOT/'resultados/download_manifest.json'
    for kind,url,relative in ASSETS:
        destination=ROOT/relative;destination.parent.mkdir(parents=True,exist_ok=True)
        if destination.exists():raise FileExistsError(f'Preserve existing file: {destination}')
        start=time.time();request=urllib.request.Request(url,headers={'User-Agent':'MestradoPUC-Educational-Experiment/1.0'})
        with urllib.request.urlopen(request,timeout=90) as response,destination.with_suffix(destination.suffix+'.part').open('wb') as handle:
            headers={k:response.headers.get(k) for k in ['Content-Type','Content-Length','Last-Modified','ETag']};final_url=response.url;shutil.copyfileobj(response,handle,length=4*1024*1024)
        destination.with_suffix(destination.suffix+'.part').replace(destination)
        row={'kind':kind,'source_url':url,'final_url':final_url,'path':relative,'downloaded_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'elapsed_s':time.time()-start,'size_bytes':destination.stat().st_size,'sha256':sha(destination),'headers':headers};records.append(row);out.write_text(json.dumps(records,indent=2)+'\n');print(json.dumps(row),flush=True)
    archive=ROOT/'datasets/construction-ppe.zip';target=ROOT/'datasets/original';target.mkdir(exist_ok=False);target=target.resolve()
    with zipfile.ZipFile(archive) as zf:
        infos=zf.infolist();total=sum(i.file_size for i in infos)
        if total>2*1024**3:raise RuntimeError('Unexpected extraction size >2 GiB')
        for info in infos:
            p=PurePosixPath(info.filename)
            if p.is_absolute() or '..' in p.parts or '\\' in info.filename or ':' in info.filename or stat.S_ISLNK(info.external_attr>>16):raise ValueError(f'Unsafe ZIP member: {info.filename}')
            resolved=(target/Path(*p.parts)).resolve()
            if not resolved.is_relative_to(target):raise ValueError('ZIP target escapes destination')
        zf.extractall(target)
    (ROOT/'resultados/extraction_manifest.json').write_text(json.dumps({'source_zip_sha256':sha(archive),'destination':target.relative_to(ROOT).as_posix(),'members':len(infos),'uncompressed_bytes':total,'path_traversal_checked':True,'symlinks_rejected':True,'license_declared_by_primary_source':'AGPL-3.0','license_source':'https://docs.ultralytics.com/datasets/detect/construction-ppe/'},indent=2)+'\n')
    print('Extraction complete',flush=True)

if __name__=='__main__':main()
