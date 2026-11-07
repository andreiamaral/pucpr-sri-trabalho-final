from pathlib import Path
import hashlib,json
ROOT=Path(__file__).resolve().parents[1]
source=ROOT.parent/'lidar_odom_2026-10-18/scripts/odom_driver.py'
text=source.read_text()
text=text.replace('Native Webots sensor adapter, wheel-encoder odometry, and synchronized ROS TF.','Webots measured wheel encoders and synchronized odometry for PID position control.')
text=text.replace("self.lidar=self.robot.getDevice('LDS-01');self.lidar.enable(SAMPLE_MS)\n        self.enable_ns=round(self.robot.getTime()*1e9);self.next_scan_ns=self.enable_ns+SAMPLE_MS*1000000","self.enable_ns=round(self.robot.getTime()*1e9)")
text=text.replace("self.scanpub=self.node.create_publisher(LaserScan,'/mestrado_mapa/scan',10)\n        ", '')
text=text[:text.index('        # Webots fixed Lidar renders one instantaneous image')]
start=text.index("        config={'adapter'");end=text.index('\n\n    def command',start)
text=text[:start]+'''        config={'adapter':'Webots native wheel PositionSensors -> encoder odometry; LiDAR disabled', 'basic_time_step_ms':self.dt_ms,'wheel_radius_m':RADIUS,'wheel_separation_nominal_m':SEPARATION_NOMINAL,'wheel_separation_effective_m':SEPARATION_EFFECTIVE,'wheel_separation_multiplier':1.112,'odometry_source':'measured wheel PositionSensors; exact differential-drive arc integration','odometry_covariance':'not estimated; ROS arrays remain zero placeholders','base_to_lidar_xyz':LIDAR_OFFSET}
        (self.folder/'odometry_config.json').write_text(json.dumps(config,indent=2)+'\\n')'''+text[end:]
text=text.replace('/mestrado_mapa/','/mestrado_pid/').replace('MESTRADO_MAP_RUN','MESTRADO_PID_RUN').replace('sensor_acquisitions.jsonl','driver_errors.jsonl')
(ROOT/'scripts/pid_odom_driver.py').write_text(text)
(ROOT/'assets/driver_derivation.json').write_text(json.dumps({'source_path':str(source),'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'output':'scripts/pid_odom_driver.py','changes':['new ROS namespace and run environment variable','LiDAR acquisition disabled; physical sensor retained','encoder integration and motor actuation unchanged']},indent=2)+'\n')
