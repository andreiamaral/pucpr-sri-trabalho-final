"""Exact official wheel, bounded 1 MiB requests, four concurrent connections."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import hashlib,json,time,urllib.request
ROOT=Path(__file__).resolve().parent
URL='https://files.pythonhosted.org/packages/6e/89/f7a07dc961b60645dbbf42e80f2bc85ade7feb9a491b11a1e973aa00071f/nvidia_nccl_cu12-2.27.5-py3-none-manylinux2014_x86_64.manylinux_2_17_x86_64.whl'
EXPECTED='ad730cf15cb5d25fe849c6e6ca9eb5b76db16a80f13f425ac68d8e2e55624457';SIZE=322348229;BLOCK=1024*1024
target=ROOT.parent/'runtime_downloads_2026-10-18'/'segmented'/URL.rsplit('/',1)[1];target.parent.mkdir(exist_ok=True)
if target.exists():raise FileExistsError('Preserve existing file')
start=time.monotonic();record={'url':URL,'expected_sha256':EXPECTED,'path':str(target),'ranges':[],'prior_attempts_preserved':True,'connections':4,'bytes_received':0,'verified':False};log=ROOT/'resultados/nccl_official_segmented.json'
def fetch(offset):
    end=min(offset+BLOCK,SIZE)-1;t=time.monotonic()
    for retry in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request(URL,headers={'Range':f'bytes={offset}-{end}'}),timeout=10) as response:
                if response.status!=206 or response.headers.get('Content-Range')!=f'bytes {offset}-{end}/{SIZE}':raise ValueError('Unexpected range response')
                chunk=response.read(end-offset+2)
            if len(chunk)!=end-offset+1:raise ValueError('Unexpected response length')
            return offset,chunk,{'start':offset,'end':end,'elapsed_s':time.monotonic()-t,'retry':retry}
        except (TimeoutError,OSError):
            if retry==2:raise
try:
    with target.open('xb') as out,ThreadPoolExecutor(max_workers=4) as pool:
        futures=[pool.submit(fetch,i) for i in range(0,SIZE,BLOCK)]
        for future in as_completed(futures):
            offset,chunk,detail=future.result();out.seek(offset);out.write(chunk);out.flush();record['ranges'].append(detail);record['bytes_received']+=len(chunk);record['elapsed_s']=time.monotonic()-start
            log.write_text(json.dumps(record,indent=2)+'\n')
    digest=hashlib.sha256(target.read_bytes()).hexdigest();record.update(sha256=digest,verified=digest==EXPECTED and record['bytes_received']==SIZE)
    if not record['verified']:raise ValueError('Integrity mismatch')
except Exception as exc:record['error']=repr(exc);raise
finally:log.write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps({k:v for k,v in record.items() if k!='ranges'},indent=2))
