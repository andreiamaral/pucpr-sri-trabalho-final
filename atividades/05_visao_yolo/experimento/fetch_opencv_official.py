"""Fetch the pinned Linux abi3 OpenCV wheel via official PyPI metadata."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import hashlib,json,time,urllib.request
ROOT=Path(__file__).resolve().parent
meta_url='https://pypi.org/pypi/opencv-python/4.11.0.86/json'
metadata_path=ROOT/'resultados/opencv_official_metadata.json'
if metadata_path.exists():files=[json.loads(metadata_path.read_text(encoding='utf-8-sig'))]
else:
    with urllib.request.urlopen(meta_url,timeout=20) as r:metadata=json.load(r)
    files=[p for p in metadata['urls'] if 'cp37-abi3-manylinux' in p['filename'] and 'x86_64' in p['filename'] and p['filename'].endswith('.whl')]
if len(files)!=1:raise ValueError('Ambiguous Linux OpenCV wheel')
p=files[0];target=ROOT.parent/'runtime_downloads_remaining_2026-10-18'/p['filename']
record={'metadata_url':meta_url,'url':p['url'],'path':str(target),'size':p['size'],'expected_sha256':p['digests']['sha256'],'bytes_received':0,'ranges':[],'verified':False};start=time.monotonic();log=ROOT/'resultados/opencv_official_segmented.json'
def save():
    record['elapsed_s']=time.monotonic()-start;tmp=log.with_suffix('.tmp');tmp.write_text(json.dumps(record,indent=2)+'\n');tmp.replace(log)
def fetch(offset):
    end=min(offset+1048576,p['size'])-1;t=time.monotonic()
    for retry in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request(p['url'],headers={'Range':f'bytes={offset}-{end}'}),timeout=10) as r:
                if r.status!=206 or r.headers.get('Content-Range')!=f'bytes {offset}-{end}/{p["size"]}':raise ValueError('Content-Range differs')
                chunk=r.read(end-offset+2)
            if len(chunk)!=end-offset+1:raise ValueError('Range length differs')
            return offset,chunk,{'offset':offset,'bytes':len(chunk),'elapsed_s':time.monotonic()-t,'retry':retry}
        except (TimeoutError,OSError):
            if retry==2:raise
try:
    with target.open('xb') as out,ThreadPoolExecutor(max_workers=4) as pool:
        futures=[pool.submit(fetch,i) for i in range(0,p['size'],1048576)]
        for future in as_completed(futures):
            offset,chunk,details=future.result();out.seek(offset);out.write(chunk);out.flush();record['bytes_received']+=len(chunk);record['ranges'].append(details);save()
    record['sha256']=hashlib.sha256(target.read_bytes()).hexdigest();record['verified']=record['sha256']==record['expected_sha256'] and record['bytes_received']==p['size']
    if not record['verified']:raise ValueError('Integrity check failed')
except Exception as exc:record['error']=repr(exc);raise
finally:save()
print(json.dumps({k:v for k,v in record.items() if k!='ranges'},indent=2))
