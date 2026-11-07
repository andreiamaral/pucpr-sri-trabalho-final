#!/usr/bin/env python3
"""Fetch the small remaining Python wheels from official PyPI; never install."""
import argparse,concurrent.futures as cf,datetime as dt,gzip,hashlib,json,os,re,time,urllib.request
from pathlib import Path
from packaging.tags import cpython_tags,compatible_tags
from packaging.utils import parse_wheel_filename
from packaging.requirements import Requirement
ROOT=Path(__file__).resolve().parents[1]
CACHE=ROOT.parent/'runtime_downloads_2026-10-18/segmented'
BLOCK=1024*1024
PLATFORMS=['manylinux_2_28_x86_64','manylinux_2_27_x86_64','manylinux_2_17_x86_64','manylinux2014_x86_64','manylinux2010_x86_64','linux_x86_64']
TAGS=set(cpython_tags((3,12),['cp312','abi3','none'],PLATFORMS))|set(compatible_tags((3,12),'cp312',PLATFORMS))
SPECS=[('sympy','1.14.0'),('mpmath','1.3.0'),('networkx','3.7'),('fsspec','2026.9.0'),('ultralytics','8.3.221'),('ultralytics-thop',None),('polars',None)]
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(4*BLOCK),b''):h.update(block)
    return h.hexdigest()
def fetch_meta(name,version):
    url=f'https://pypi.org/pypi/{name}/'+(f'{version}/' if version else '')+'json'
    for retry in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request(url,headers={'Accept-Encoding':'gzip'}),timeout=30) as response:
                body=response.read();encoding=response.headers.get('Content-Encoding')
            data=json.loads(gzip.decompress(body) if encoding=='gzip' else body);break
        except (OSError,TimeoutError):
            if retry==2:raise
    candidates=[]
    for item in data['urls']:
        if item['packagetype']!='bdist_wheel' or item.get('yanked'):continue
        if parse_wheel_filename(item['filename'])[3]&TAGS:candidates.append(item)
    if len(candidates)!=1:raise RuntimeError(f'{name}: ambiguous compatible wheels {[r["filename"] for r in candidates]}')
    return data,candidates[0],url
def download(item,record,log):
    target=(CACHE/item['filename']).resolve()
    if not target.is_relative_to(CACHE.resolve()):raise ValueError('Escaping cache')
    if target.exists():
        if sha(target)!=item['digests']['sha256']:raise RuntimeError('Existing wheel differs')
        record.update(path=str(target),sha256=sha(target),verified=True,reused=True);return
    size=item['size'];url=item['url'];part=target.with_name(target.name+'.'+dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'.part')
    if not url.startswith('https://files.pythonhosted.org/'):raise ValueError('Unofficial wheel URL')
    record.update(path=str(target),partial_path=str(part),bytes_received=0,ranges=[])
    def chunk(offset):
        end=min(offset+BLOCK,size)-1
        for retry in range(4):
            try:
                with urllib.request.urlopen(urllib.request.Request(url,headers={'Range':f'bytes={offset}-{end}'}),timeout=20) as response:
                    if response.status!=206 or response.headers.get('Content-Range')!=f'bytes {offset}-{end}/{size}':raise ValueError('Wrong Content-Range')
                    body=response.read(end-offset+2)
                if len(body)!=end-offset+1:raise ValueError('Wrong chunk length')
                return offset,body,{'start':offset,'end':end,'retry':retry}
            except (OSError,TimeoutError):
                if retry==3:raise
    with part.open('xb') as output,cf.ThreadPoolExecutor(max_workers=4) as pool:
        for future in cf.as_completed([pool.submit(chunk,i) for i in range(0,size,BLOCK)]):
            offset,body,detail=future.result();output.seek(offset);output.write(body);output.flush();record['bytes_received']+=len(body);record['ranges'].append(detail);log.write_text(json.dumps(record,indent=2)+'\n')
    digest=sha(part)
    if digest!=item['digests']['sha256'] or part.stat().st_size!=size:raise RuntimeError('Wheel integrity mismatch')
    if target.exists():raise FileExistsError(target)
    os.rename(part,target);record.update(sha256=digest,verified=True)
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--only-polars',action='store_true');parser.add_argument('--output-name',default='setup_python_wheels');args=parser.parse_args()
    if not re.fullmatch('setup_python_wheels(?:_[a-z0-9]+)?',args.output_name):raise ValueError('Invalid output directory name')
    CACHE.mkdir(parents=True,exist_ok=True);out=ROOT/'resultados'/args.output_name;out.mkdir(exist_ok=False);records=[];specs=[('polars',None)] if args.only_polars else list(SPECS)
    for name,version in specs:
        start=time.perf_counter();log=out/(name+'.json');record={'name':name,'requested_version':version,'started_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'verified':False}
        try:
            data,item,url=fetch_meta(name,version);(out/(name+'_pypi.json')).write_text(json.dumps(data,indent=2)+'\n');record.update(version=data['info']['version'],metadata_url=url,wheel_metadata=item)
            if name=='polars':
                for raw in data['info'].get('requires_dist') or []:
                    dep=Requirement(raw)
                    if dep.name.startswith('polars-runtime') and (dep.marker is None or dep.marker.evaluate({'extra':'','sys_platform':'linux','platform_machine':'x86_64','python_version':'3.12'})):
                        exact=[s.version for s in dep.specifier if s.operator=='==']
                        if len(exact)!=1:raise RuntimeError('Expected pinned Polars runtime dependency')
                        specs.append((dep.name,exact[0]))
            download(item,record,log);print(f'{name} {record["version"]}: verified',flush=True)
        except Exception as exc:record['error']=repr(exc);raise
        finally:
            record['elapsed_s']=time.perf_counter()-start;log.write_text(json.dumps(record,indent=2)+'\n');records.append(record);(out/'manifest.json').write_text(json.dumps({'wheels':records},indent=2)+'\n')
if __name__=='__main__':main()
