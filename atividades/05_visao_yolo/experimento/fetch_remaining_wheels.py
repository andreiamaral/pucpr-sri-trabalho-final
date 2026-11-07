"""Download five exact CUDA-runtime dependencies from official PyPI metadata."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import hashlib,json,time,urllib.request,datetime
ROOT=Path(__file__).resolve().parent
TARGET=ROOT.parent/'runtime_downloads_remaining_2026-10-18';TARGET.mkdir(exist_ok=True)
PACKAGES={'nvidia-nvshmem-cu12':'3.3.20','triton':'3.5.1','nvidia-nvjitlink-cu12':'12.8.93','nvidia-nvtx-cu12':'12.8.90','nvidia-cufile-cu12':'1.13.1.3'}
BLOCK=1024*1024;start=time.monotonic();record={'started_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'verified':False,'connections':8,'packages':{}}
log=ROOT/'resultados/remaining_wheels_official.json'
def save():
    record['elapsed_s']=time.monotonic()-start
    tmp=log.with_suffix('.tmp');tmp.write_text(json.dumps(record,indent=2)+'\n');tmp.replace(log)
for package,version in PACKAGES.items():
    meta_url=f'https://pypi.org/pypi/{package}/{version}/json'
    with urllib.request.urlopen(meta_url,timeout=20) as response:meta=json.load(response)
    candidates=[r for r in meta['urls'] if r['filename'].endswith('.whl') and 'x86_64' in r['filename'] and 'manylinux' in r['filename'] and ('cp312-' in r['filename'] if package=='triton' else 'py3-none-' in r['filename'])]
    if len(candidates)!=1:raise ValueError(f'Ambiguous wheel {package}: {[r["filename"] for r in candidates]}')
    item=candidates[0];target=TARGET/item['filename']
    if target.exists():raise FileExistsError('Preserve prior download: '+str(target))
    record['packages'][package]={'version':version,'metadata_url':meta_url,'url':item['url'],'filename':item['filename'],'expected_sha256':item['digests']['sha256'],'size':item['size'],'path':str(target),'bytes_received':0,'ranges':[],'verified':False}
save()
def fetch(package,offset):
    p=record['packages'][package];end=min(offset+BLOCK,p['size'])-1;t=time.monotonic()
    for retry in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request(p['url'],headers={'Range':f'bytes={offset}-{end}'}),timeout=10) as response:
                if not (response.status==206 and response.headers.get('Content-Range')==f'bytes {offset}-{end}/{p["size"]}') and not (offset==0 and end+1==p['size'] and response.status==200):raise ValueError('Invalid Content-Range')
                chunk=response.read(end-offset+2)
            if len(chunk)!=end-offset+1:raise ValueError('Range body length differs')
            return package,offset,chunk,{'offset':offset,'bytes':len(chunk),'elapsed_s':time.monotonic()-t,'retry':retry}
        except (TimeoutError,OSError):
            if retry==2:raise
handles={}
try:
    for package,p in record['packages'].items():handles[package]=Path(p['path']).open('xb')
    with ThreadPoolExecutor(max_workers=8) as pool:
        futures=[pool.submit(fetch,package,offset) for package,p in record['packages'].items() for offset in range(0,p['size'],BLOCK)]
        for future in as_completed(futures):
            package,offset,chunk,details=future.result();out=handles[package];out.seek(offset);out.write(chunk);out.flush();p=record['packages'][package];p['bytes_received']+=len(chunk);p['ranges'].append(details);save()
    for handle in handles.values():handle.close()
    for p in record['packages'].values():
        p['sha256']=hashlib.sha256(Path(p['path']).read_bytes()).hexdigest();p['verified']=p['sha256']==p['expected_sha256'] and p['bytes_received']==p['size']
    record['verified']=all(p['verified'] for p in record['packages'].values())
    if not record['verified']:raise ValueError('Final integrity check failed')
except Exception as exc:record['error']=repr(exc);raise
finally:
    for handle in handles.values():handle.close()
    save()
print(json.dumps({'verified':record['verified'],'elapsed_s':record['elapsed_s'],'packages':[{k:v for k,v in p.items() if k!='ranges'} for p in record['packages'].values()]},indent=2))
