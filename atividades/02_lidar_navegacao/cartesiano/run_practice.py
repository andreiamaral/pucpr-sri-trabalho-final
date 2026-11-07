"""Nova coleta/conversão/gráfico em pasta própria, preservando as evidências anteriores."""
from pathlib import Path
import datetime as dt
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def main():
    run = ROOT/'attempts'/dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    capture = run/'capture'
    capture.mkdir(parents=True,exist_ok=False)
    (run/'dados').mkdir()
    for p in (ROOT/'capture').iterdir():
        if p.is_file() and p.suffix in ['.py','.sdf']:
            shutil.copy2(p,capture/p.name)
    subprocess.run([sys.executable,str(capture/'run_capture.py')],check=True)
    subprocess.run([sys.executable,str(ROOT/'convert_scan.py'),str(run/'dados/laserscan_gazebo_20scans.json'),
                    '--output',str(run/'resultados')],check=True)
    subprocess.run([sys.executable,str(ROOT/'plot_lidar.py'),str(run/'resultados')],check=True)
    print(run)


if __name__=='__main__':
    main()
