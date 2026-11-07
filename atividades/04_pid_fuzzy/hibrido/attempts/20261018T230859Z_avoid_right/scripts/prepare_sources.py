from pathlib import Path
import hashlib,json
ROOT=Path(__file__).resolve().parents[1]
if (ROOT/'scripts/hybrid_controller.py').exists():raise RuntimeError('One-time bootstrap already completed; preserve final sources')
pid=ROOT.parent/'pid_turtlebot3_2026-10-18/scripts/pid_controller.py'
lidar=ROOT.parent/'lidar_odom_2026-10-18/scripts/odom_driver.py'
text=pid.read_text();core=text[text.index('class PID:'):text.index('class Controller(Node):')]
(ROOT/'scripts/pid_core.py').write_text('import math\ndef wrap(a):return math.atan2(math.sin(a),math.cos(a))\ndef clip(x,a,b):return max(a,min(b,x))\n\n'+core)
text=lidar.read_text().replace('/mestrado_mapa/','/mestrado_hybrid/').replace('MESTRADO_MAP_RUN','MESTRADO_HYBRID_RUN').replace("self.command,10)","self.command,1)")
(ROOT/'scripts/hybrid_driver.py').write_text(text)
(ROOT/'assets/source_derivation.json').write_text(json.dumps({'pid_source':{'path':str(pid),'sha256':hashlib.sha256(pid.read_bytes()).hexdigest()},'lidar_driver_source':{'path':str(lidar),'sha256':hashlib.sha256(lidar.read_bytes()).hexdigest()},'changes':['new ROS namespace and run variable','motor command subscriber KEEP_LAST depth1 to avoid stale command backlog','PID class preserved; scanner/encoders and timestamps preserved']},indent=2)+'\n')
