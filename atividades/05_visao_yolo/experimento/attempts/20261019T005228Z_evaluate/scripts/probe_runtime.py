#!/usr/bin/env python3
"""Read-only runtime/GPU probe. No package installation or private media access."""
import argparse
import datetime as dt
import importlib.metadata as meta
import importlib.util
import json
import platform
import shutil
import subprocess
import sys
import time
from pathlib import Path

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--label',required=True);parser.add_argument('--out',type=Path,required=True);args=parser.parse_args()
    packages={}
    for name in ['torch','torchvision','ultralytics','numpy','opencv-python','pillow','onnxruntime-directml','onnxruntime-gpu','rclpy']:
        try:packages[name]=meta.version(name)
        except meta.PackageNotFoundError:packages[name]=None
    result={'label':args.label,'checked_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'python':sys.version,'executable':sys.executable,'platform':platform.platform(),'packages':packages,'module_available':{name:bool(importlib.util.find_spec(name)) for name in ['torch','torchvision','ultralytics','numpy','cv2','rclpy']},'disk':dict(zip(['total','used','free'],shutil.disk_usage(args.out.parent if args.out.parent.exists() else Path.cwd())))}
    nvidia=shutil.which('nvidia-smi')
    if not nvidia and Path('/usr/lib/wsl/lib/nvidia-smi').exists():nvidia='/usr/lib/wsl/lib/nvidia-smi'
    if nvidia:
        command=[nvidia,'--query-gpu=name,driver_version,memory.total,memory.free,compute_cap','--format=csv,noheader']
        process=subprocess.run(command,capture_output=True,text=True,timeout=30);result['nvidia_smi']={'command':command,'returncode':process.returncode,'stdout':process.stdout,'stderr':process.stderr}
    if result['module_available']['torch']:
        import torch
        result['torch']={'version':torch.__version__,'cuda_build':torch.version.cuda,'cuda_available':torch.cuda.is_available(),'compiled_architectures':torch.cuda.get_arch_list() if torch.cuda.is_available() else [],'devices':[]}
        for index in range(torch.cuda.device_count()):
            properties=torch.cuda.get_device_properties(index);result['torch']['devices'].append({'index':index,'name':properties.name,'compute_capability':list(torch.cuda.get_device_capability(index)),'total_memory':properties.total_memory})
        if torch.cuda.is_available():
            torch.manual_seed(20261018);a=torch.randn(256,256,device='cuda:0');torch.cuda.synchronize();start=time.perf_counter();b=a@a.T;torch.cuda.synchronize()
            result['torch']['cuda_smoke']={'operation':'256x256 float32 A @ A.T','device':str(b.device),'finite':bool(torch.isfinite(b).all().item()),'elapsed_s':time.perf_counter()-start,'allocated_bytes':torch.cuda.memory_allocated(0)}
    args.out.parent.mkdir(parents=True,exist_ok=True);args.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf-8');print(json.dumps(result,indent=2,allow_nan=False))

if __name__=='__main__':main()
