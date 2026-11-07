from pathlib import Path
from urllib.request import urlopen
import hashlib
import json
import os
import re

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'assets' / 'webots'
BASE = 'https://raw.githubusercontent.com/cyberbotics/webots/R2025a/'
todo = ['projects/robots/robotis/turtlebot/protos/TurtleBot3Burger.proto', 'projects/devices/robotis/protos/RobotisLds01.proto']
seen, records = set(), []
while todo:
    relative = todo.pop(0)
    if relative in seen:
        continue
    seen.add(relative)
    path = ASSETS / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    original = path.with_suffix(path.suffix + '.source')
    if original.exists():
        raw = original.read_bytes()
    else:
        raw = urlopen(BASE + relative, timeout=30).read()
        original.write_bytes(raw)
    local = raw
    if relative.endswith('.proto'):
        text = raw.decode()
        def replace(match):
            dependency = match.group(1)
            todo.append(dependency)
            return '"' + os.path.relpath(ASSETS / dependency, path.parent).replace('\\', '/') + '"'
        text = re.sub(r'"webots://([^"\n]+)"', replace, text)
        for candidate in re.findall(r'"([^"\n]+\.(?:obj|png|jpg|jpeg|proto|stl|dae))"', text):
            if relative.endswith('/TireRubber.proto'):
                candidate = candidate.replace("' + fields.type.value + '", "bike")
            if '%' in candidate or '://' in candidate:
                continue
            if "'" in candidate or ' ' in candidate:
                continue
            dependency = (path.parent / candidate).resolve()
            try:
                dep_rel = dependency.relative_to(ASSETS.resolve()).as_posix()
                todo.append(dep_rel)
            except ValueError:
                pass
        local = text.encode()
    path.write_bytes(local)
    records.append({'path': str(path.relative_to(ROOT)).replace('\\','/'), 'url': BASE+relative,
                    'source_sha256': hashlib.sha256(raw).hexdigest(), 'local_sha256': hashlib.sha256(local).hexdigest(), 'size_bytes': len(local),
                    'change': 'webots:// URI remapping to local relative assets only' if local != raw else 'none'})
    print(relative, len(raw), flush=True)
(ROOT / 'assets' / 'manifest.json').write_text(json.dumps(records, indent=2)+'\n')
