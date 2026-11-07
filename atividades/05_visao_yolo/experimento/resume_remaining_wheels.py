"""Resume only missing 1 MiB ranges; collect failures without abandoning successes."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import datetime,hashlib,json,time,urllib.request
ROOT=Path(__file__).resolve().parent;BLOCK=1024*1024
source=ROOT/'resultados/remaining_wheels_official.json'
record=json.loads(source.read_text());record.update(resumed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),prior_manifest_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),verified=False,rounds=[])
meta=json.loads((ROOT/'resultados/opencv_official_metadata.json').read_text(encoding='utf-8-sig'))
record['packages']['opencv-python']={'version':'4.11.0.86','metadata_url':'https://pypi.org/pypi/opencv-python/4.11.0.86/json','url':meta['url'],'filename':meta['filename'],'expected_sha256':meta['digests']['sha256'],'size':meta['size'],'path':str(ROOT.parent/'runtime_downloads_remaining_2026-10-18'/meta['filename']),'bytes_received':0,'ranges':[],'verified':False}
log=ROOT/'resultados/remaining_wheels_official_resumed.json'
if log.exists():raise FileExistsError('Preserve earlier resume record')
start=time.monotonic();handles={};done={};errors=[]
def save():
    record['resume_elapsed_s']=time.monotonic()-start;tmp=log.with_suffix('.tmp');tmp.write_text(json.dumps(record,indent=2)+'\n');tmp.replace(log)
def fetch(package,offset):
    p=record['packages'][package];end=min(offset+BLOCK,p['size'])-1;t=time.monotonic()
    for retry in range(2):
        try:
            with urllib.request.urlopen(urllib.request.Request(p['url'],headers={'Range':f'bytes={offset}-{end}','User-Agent':'MestradoPUC-dataset-practice/1.0'}),timeout=10) as response:
                if not (response.status==206 and response.headers.get('Content-Range')==f'bytes {offset}-{end}/{p["size"]}') and not (offset==0 and end+1==p['size'] and response.status==200):raise ValueError('Range mismatch')
                chunk=response.read(end-offset+2)
            if len(chunk)!=end-offset+1:raise ValueError('Body length differs')
            return package,offset,chunk,{'offset':offset,'bytes':len(chunk),'sha256':hashlib.sha256(chunk).hexdigest(),'elapsed_s':time.monotonic()-t,'retry':retry}
        except Exception as exc:
            if retry==1:return package,offset,None,{'offset':offset,'error':repr(exc),'elapsed_s':time.monotonic()-t}
try:
    for package,p in record['packages'].items():
        path=Path(p['path']);done[package]={r['offset'] for r in p['ranges']}
        if p['ranges']:
            if not path.exists() or path.stat().st_size<max(r['offset']+r['bytes'] for r in p['ranges']):raise ValueError('Recorded partial missing')
            handles[package]=path.open('r+b')
        elif path.exists():handles[package]=path.open('r+b')
        else:handles[package]=path.open('xb')
    for round_index in range(3):
        pending=[(name,i) for name,p in record['packages'].items() for i in range(0,p['size'],BLOCK) if i not in done[name]]
        if not pending:break
        round_record={'index':round_index,'requested_ranges':len(pending),'errors':[]};record['rounds'].append(round_record);save()
        with ThreadPoolExecutor(max_workers=8) as pool:
            futures=[pool.submit(fetch,name,i) for name,i in pending]
            for future in as_completed(futures):
                package,offset,chunk,details=future.result();p=record['packages'][package]
                if chunk is None:round_record['errors'].append({'package':package,**details});save();continue
                out=handles[package];out.seek(offset);out.write(chunk);out.flush();done[package].add(offset);p['ranges'].append(details);p['bytes_received']=sum(r['bytes'] for r in p['ranges'])
                if len(done[package])==(p['size']+BLOCK-1)//BLOCK:
                    p['sha256']=hashlib.sha256(Path(p['path']).read_bytes()).hexdigest();p['verified']=p['sha256']==p['expected_sha256'] and p['bytes_received']==p['size']
                save()
    record['verified']=all(p['verified'] for p in record['packages'].values())
    if not record['verified']:raise RuntimeError('Some ranges failed or integrity mismatch; successful chunks preserved')
except Exception as exc:record['error']=repr(exc);raise
finally:
    for handle in handles.values():handle.close()
    save()
print(json.dumps({'verified':record['verified'],'resume_elapsed_s':record['resume_elapsed_s'],'packages':[{k:v for k,v in p.items() if k!='ranges'} for p in record['packages'].values()]},indent=2))
