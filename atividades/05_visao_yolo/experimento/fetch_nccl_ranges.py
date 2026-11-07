"""Retrieve one verified official wheel using bounded HTTP Range requests."""
from pathlib import Path
import datetime,hashlib,json,time,urllib.request
ROOT=Path(__file__).resolve().parent
URL='https://files.pythonhosted.org/packages/6e/89/f7a07dc961b60645dbbf42e80f2bc85ade7feb9a491b11a1e973aa00071f/nvidia_nccl_cu12-2.27.5-py3-none-manylinux2014_x86_64.manylinux_2_17_x86_64.whl'
EXPECTED='ad730cf15cb5d25fe849c6e6ca9eb5b76db16a80f13f425ac68d8e2e55624457';SIZE=322348229;BLOCK=4*1024*1024
target=ROOT.parent/'runtime_downloads_2026-10-18'/'ranges'/URL.rsplit('/',1)[1];target.parent.mkdir(exist_ok=True)
if target.exists():raise FileExistsError('Preserve existing file')
start=time.monotonic();digest=hashlib.sha256();count=0;record={'source':URL,'metadata_source':'https://pypi.org/pypi/nvidia-nccl-cu12/2.27.5/json','expected_sha256':EXPECTED,'path':str(target),'started_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'prior_full_request':'Stopped only own Windows downloader after prolonged wait; incomplete file preserved in parent directory. Original WSL pip unchanged.','ranges':[]}
log=ROOT/'resultados/nccl_official_download_ranges.json'
try:
    with target.open('xb') as out:
        for offset in range(0,SIZE,BLOCK):
            end=min(offset+BLOCK,SIZE)-1;t=time.monotonic()
            request=urllib.request.Request(URL,headers={'Range':f'bytes={offset}-{end}'})
            with urllib.request.urlopen(request,timeout=30) as response:
                expected_range=f'bytes {offset}-{end}/{SIZE}'
                if response.status!=206 or response.headers.get('Content-Range')!=expected_range:raise ValueError('Range mismatch: '+str(dict(response.headers)))
                chunk=response.read(end-offset+2)
            if len(chunk)!=end-offset+1:raise ValueError('Wrong range body length')
            out.write(chunk);out.flush();digest.update(chunk);count+=len(chunk)
            record['ranges'].append({'start':offset,'end':end,'elapsed_s':time.monotonic()-t})
            record.update(bytes=count,elapsed_s=time.monotonic()-start)
            log.write_text(json.dumps(record,indent=2)+'\n')
    record.update(sha256=digest.hexdigest(),verified=digest.hexdigest()==EXPECTED and count==SIZE)
    if not record['verified']:raise ValueError('Integrity mismatch')
except Exception as exc:
    record.update(verified=False,error=repr(exc));raise
finally:log.write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps({k:v for k,v in record.items() if k!='ranges'},indent=2))
