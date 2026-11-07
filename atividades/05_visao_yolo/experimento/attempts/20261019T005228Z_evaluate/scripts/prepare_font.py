#!/usr/bin/env python3
"""Prepare Ultralytics' standard plot font in this task's isolated config only."""
import datetime as dt,hashlib,json,urllib.request
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
TARGET=Path('/home/andre/puc_simulators/a06_yolo_runtime_20261018/ultralytics_config/Arial.ttf')
URL='https://github.com/ultralytics/assets/releases/download/v0.0.0/Arial.ttf'
def main():
    record={'utc':dt.datetime.now(dt.timezone.utc).isoformat(),'url':URL,'target':str(TARGET),'reason':'Ultralytics8.3.221 check_font standard asset; no system-font installation'}
    try:
        if TARGET.exists():body=TARGET.read_bytes();record['reused']=True
        else:
            with urllib.request.urlopen(URL,timeout=30) as response:body=response.read(5*1024*1024+1)
            if len(body)>5*1024*1024 or body[:4] not in [b'\x00\x01\x00\x00',b'OTTO',b'ttcf']:raise RuntimeError('Unexpected font payload')
            TARGET.parent.mkdir(parents=True,exist_ok=True);TARGET.write_bytes(body)
        record.update(size_bytes=len(body),sha256=hashlib.sha256(body).hexdigest(),complete=True)
    except Exception as exc:record.update(complete=False,error=repr(exc));raise
    finally:(ROOT/'resultados/font_provenance.json').write_text(json.dumps(record,indent=2)+'\n')
    print(json.dumps(record,indent=2))
if __name__=='__main__':main()
