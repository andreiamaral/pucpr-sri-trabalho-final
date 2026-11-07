#!/usr/bin/env python3
"""Fixed nominal forward speed, reactive LiDAR steering, wall-clock watchdog."""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

V_NOMINAL = 0.15
W_TURN = 0.65
ENTER_M = 0.60
EXIT_M = 0.85
STALE_WALL_S = 0.50


def encode(value):
    if math.isfinite(value): return float(value)
    return 'NaN' if math.isnan(value) else ('Infinity' if value > 0 else '-Infinity')


def sectors(scan):
    buckets = {'front': [], 'left': [], 'right': []}
    for i, raw in enumerate(scan.ranges):
        angle = math.atan2(math.sin(scan.angle_min+i*scan.angle_increment), math.cos(scan.angle_min+i*scan.angle_increment))
        if math.isinf(raw) and raw > 0:
            distance = scan.range_max
        elif math.isfinite(raw) and scan.range_min <= raw <= scan.range_max:
            distance = raw
        else:
            continue
        deg = math.degrees(angle)
        if abs(deg) <= 25: buckets['front'].append(distance)
        if 30 <= deg <= 110: buckets['left'].append(distance)
        if -110 <= deg <= -30: buckets['right'].append(distance)
    return {key: min(values) if values else None for key, values in buckets.items()}


class Controller(Node):
    def __init__(self, folder, scenario, duration, drop_after):
        super().__init__('lidar_reactive_controller')
        self.folder, self.scenario, self.duration, self.drop_after = folder, scenario, duration, drop_after
        self.start_wall = time.monotonic()
        self.start_sim = None
        self.last_scan = None
        self.last_scan_sim = None
        self.latest = {'front': None, 'left': None, 'right': None}
        self.truth = None
        self.turn = 0
        self.state = 'WAIT_SCAN'
        self.events = []
        self.finished = False
        self.finish_wall = None
        self.last_command = (0.0, 0.0)
        self.drop_injected = False
        self.received = self.accepted = 0
        self.files = {name: (folder/name).open('w') for name in ('scans.jsonl','ground_truth.jsonl','commands.jsonl','telemetry.csv')}
        self.csv = csv.DictWriter(self.files['telemetry.csv'], fieldnames=['wall_elapsed','t_sim','x','y','yaw','actual_v','actual_w','cmd_v','cmd_w','state','scan_age','front','left','right','contact_total_count','contact_obstacle_count'])
        self.csv.writeheader()
        self.pub = self.create_publisher(Twist, '/mestrado_desvio/cmd_vel', 10)
        self.create_subscription(LaserScan, '/mestrado_desvio/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/mestrado_desvio/ground_truth', self.on_truth, 20)
        self.create_timer(0.05, self.tick)

    def on_scan(self, msg):
        now = time.monotonic()
        sim = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        truth_sim = None if self.truth is None else self.truth['t_sim']
        # Driver header uses ROS wall time in this launch. Never subtract the
        # Webots simulation clock from that epoch; fault injection uses truth time.
        elapsed = 0 if self.start_sim is None or truth_sim is None else truth_sim - self.start_sim
        ignored = self.drop_after is not None and elapsed >= self.drop_after
        if ignored and not self.drop_injected:
            self.drop_injected = True
            self.events.append({'event':'injected_scan_loss','t_sim':truth_sim,'scan_stamp_ros_s':sim,'wall_elapsed':now-self.start_wall,'meaning':'LaserScan still logged; controller intentionally stops accepting updates'})
        doc = {'received_wall_elapsed': now-self.start_wall, 'ground_truth_sim_time_on_receipt': truth_sim, 'accepted_for_control': not ignored,
               'header': {'stamp': {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec}, 'frame_id': msg.header.frame_id}}
        for name in ('angle_min','angle_max','angle_increment','time_increment','scan_time','range_min','range_max'):
            doc[name] = encode(getattr(msg,name))
        doc['ranges'], doc['intensities'] = [encode(v) for v in msg.ranges], [encode(v) for v in msg.intensities]
        self.files['scans.jsonl'].write(json.dumps(doc, allow_nan=False)+'\n')
        self.received += 1
        if not ignored:
            self.latest, self.last_scan, self.last_scan_sim = sectors(msg), now, sim
            self.accepted += 1

    def on_truth(self, msg):
        data = json.loads(msg.data)
        self.files['ground_truth.jsonl'].write(json.dumps(data, allow_nan=False)+'\n')
        self.truth = data
        if self.start_sim is None:
            self.start_sim = data['t_sim']

    def tick(self):
        now = time.monotonic()
        age = None if self.last_scan is None else now-self.last_scan
        sim = None if self.truth is None else self.truth['t_sim']
        elapsed_sim = 0 if sim is None else sim-self.start_sim
        # Ground truth influences only bounded run termination, never steering.
        timeout = elapsed_sim >= self.duration or now-self.start_wall > 150
        previous = self.state
        v = w = 0.0
        if timeout:
            self.state = 'FINISHED'
            if self.finish_wall is None: self.finish_wall = now
            if now-self.finish_wall >= 1.0: self.finished = True
        elif self.last_scan is None:
            self.state = 'WAIT_SCAN'
        elif age > STALE_WALL_S:
            self.state = 'STALE_SCAN_STOP'
        elif self.latest['front'] is None or self.latest['left'] is None or self.latest['right'] is None:
            self.state = 'INVALID_SCAN_STOP'
        elif elapsed_sim < 0.6:
            self.state = 'WARMUP'
        else:
            front, left, right = self.latest['front'], self.latest['left'], self.latest['right']
            if self.turn:
                if front >= EXIT_M: self.turn = 0
            elif front <= ENTER_M:
                self.turn = 1 if left >= right else -1
            if self.turn:
                self.state = 'TURN_LEFT' if self.turn > 0 else 'TURN_RIGHT'
                w = W_TURN * self.turn
            else:
                self.state, v = 'ADVANCE', V_NOMINAL
        if previous != self.state:
            self.events.append({'event':'state_change','from':previous,'to':self.state,'t_sim':sim,'wall_elapsed':now-self.start_wall,'sectors':self.latest.copy(),'scan_age':age})
            print(self.state, sim, self.latest, flush=True)
        msg = Twist(); msg.linear.x, msg.angular.z = v, w
        self.pub.publish(msg)
        self.last_command = (v,w)
        command = {'wall_elapsed':now-self.start_wall,'t_sim':sim,'v':v,'w':w,'state':self.state,'scan_age':age,'sectors':self.latest.copy()}
        self.files['commands.jsonl'].write(json.dumps(command,allow_nan=False)+'\n')
        if self.truth is not None:
            row = {key: self.truth[key] for key in ('t_sim','x','y','yaw','actual_v','actual_w','contact_total_count','contact_obstacle_count')}
            row.update(wall_elapsed=now-self.start_wall,cmd_v=v,cmd_w=w,state=self.state,scan_age=age,**self.latest)
            self.csv.writerow(row)

    def close(self):
        self.pub.publish(Twist())
        for handle in self.files.values(): handle.close()
        (self.folder/'events.json').write_text(json.dumps(self.events,indent=2,allow_nan=False)+'\n')
        (self.folder/'controller_summary.json').write_text(json.dumps({'scenario':self.scenario,'received_scans':self.received,'accepted_scans':self.accepted,'scan_loss_injected':self.drop_injected,'last_state':self.state,'last_command':self.last_command,'duration_wall_s':time.monotonic()-self.start_wall,'parameters':{'v_nominal_m_s':V_NOMINAL,'turn_rad_s':W_TURN,'enter_m':ENTER_M,'exit_m':EXIT_M,'scan_stale_wall_s':STALE_WALL_S,'control_period_wall_s':0.05,'front_degrees':[-25,25],'left_degrees':[30,110],'right_degrees':[-110,-30]}},indent=2)+'\n')


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--folder',required=True); parser.add_argument('--scenario',required=True); parser.add_argument('--duration',type=float,required=True); parser.add_argument('--drop-after',type=float)
    args=parser.parse_args(); rclpy.init(); node=Controller(Path(args.folder),args.scenario,args.duration,args.drop_after)
    try:
        while not node.finished: rclpy.spin_once(node,timeout_sec=0.1)
    finally:
        node.close(); node.destroy_node(); rclpy.shutdown()


if __name__=='__main__': main()
