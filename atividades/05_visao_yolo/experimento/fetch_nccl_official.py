"""Fetch the exact official NCCL wheel via PyPI's file host; no installation."""
from pathlib import Path
import hashlib,json,time,urllib.request
ROOT=Path(__file__).resolve().parent
URL='https://files.pythonhosted.org/packages/6e/89/f7a07dc961b60645dbbf42e80f2bc85ade7feb9a491b11a1e973aa00071f/nvidia_nccl_cu12-2.27.5-py3-none-manylinux2014_x86_64.manylinux_2_17_x86_64.whl'
EXPECTED='ad730cf15cb5d25fe849c6e6ca9eb5b76db16a80f13f425ac68d8e2e55624457'
target=ROOT.parent/'runtime_downloads_2026-10-18'/URL.rsplit('/',1)[1]
target.parent.mkdir(exist_ok=True)
if target.exists():raise FileExistsError('Preserve existing wheel')
start=time.monotonic();digest=hashlib.sha256();count=0
with urllib.request.urlopen(URL,timeout=60) as response,target.open('xb') as out:
    while True:
        chunk=response.read(1024*1024)
        if not chunk:break
        out.write(chunk);digest.update(chunk);count+=len(chunk)
record={'url':URL,'metadata_source':'https://pypi.org/pypi/nvidia-nccl-cu12/2.27.5/json','path':str(target),'sha256':digest.hexdigest(),'expected_sha256':EXPECTED,'bytes':count,'elapsed_s':time.monotonic()-start,'verified':digest.hexdigest()==EXPECTED and count==322348229}
(ROOT/'resultados/nccl_official_download.json').write_text(json.dumps(record,indent=2)+'\n')
if not record['verified']:raise ValueError('Wheel integrity mismatch; do not install')
print(json.dumps(record,indent=2))
