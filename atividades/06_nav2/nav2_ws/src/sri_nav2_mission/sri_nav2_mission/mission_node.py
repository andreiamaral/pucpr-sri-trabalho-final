"""Cliente NavigateToPose: só avança após SUCCEEDED e odom transformada em map."""
from pathlib import Path
import argparse
import csv
import datetime as dt
import json
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_msgs.msg import TFMessage
import yaml

from .mission_core import MissionGate


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Mission(Node):
    def __init__(self, cfg, out):
        super().__init__('sri_nav2_mission', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.cfg, self.out = cfg, out
        self.gate = MissionGate(cfg['goals'], cfg['arrival_tolerance_m'])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.state_client = self.create_client(GetState, 'bt_navigator/get_state')
        self.state_future = None
        self.nav_active = False
        self.initial = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/sri/truth', self.on_truth, qos_profile_sensor_data)
        self.started = time.monotonic()
        self.started_utc = dt.datetime.now(dt.timezone.utc).isoformat()
        self.last_initial = 0.0
        self.pose = self.truth = None
        self.truth_received = None
        self.truth_frames = set()
        self.pose_received = 0.0
        self.goal_started = None
        self.goal_handle = None
        self.finished = False
        self.failure = None
        self.events = []
        self.rows = []
        self.results = []
        self.truth_rows = []
        self.last_row_sim = -1.0
        self.tf_failures = 0
        # O watchdog precisa continuar contando mesmo se /clock parar ou ainda não existir.
        self.timer = self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def sim_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def event(self, kind, **data):
        row = {'event': kind, 'wall_elapsed_s': time.monotonic() - self.started, 'sim_s': self.sim_s(), **data}
        self.events.append(row)
        with (self.out / 'events.jsonl').open('a', encoding='utf-8') as f:
            f.write(json.dumps(row, allow_nan=False) + '\n')
        self.get_logger().info(json.dumps(row, ensure_ascii=False))

    def on_truth(self, msg):
        for t in msg.transforms:
            if t.child_frame_id not in self.truth_frames:
                self.truth_frames.add(t.child_frame_id)
                self.event('truth_frame_observed', parent=t.header.frame_id, child=t.child_frame_id)
            if t.child_frame_id.split('::')[-1] in ['turtlebot3_burger', 'burger']:
                self.truth = [t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation)]
                self.truth_received = time.monotonic()
                self.truth_rows.append([self.sim_s(), *self.truth])

    def on_odom(self, msg):
        # map <- odom é consultada no instante da medição, não no instante mais recente.
        try:
            tf = self.buffer.lookup_transform(self.cfg['frame'], msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except TransformException:
            self.tf_failures += 1
            return
        angle = yaw(tf.transform.rotation)
        p = msg.pose.pose.position
        x = tf.transform.translation.x + math.cos(angle) * p.x - math.sin(angle) * p.y
        y = tf.transform.translation.y + math.sin(angle) * p.x + math.cos(angle) * p.y
        self.pose = [x, y, yaw(msg.pose.pose.orientation) + angle]
        self.pose_received = time.monotonic()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if stamp - self.last_row_sim >= 0.05:
            self.rows.append([stamp, self.gate.active if self.gate.active is not None else -1, p.x, p.y,
                              *self.pose, msg.twist.twist.linear.x, msg.twist.twist.angular.z])
            self.last_row_sim = stamp

    def tick(self):
        now = time.monotonic()
        if self.finished:
            return
        pose_fresh = self.pose is not None and now-self.pose_received <= self.cfg['pose_max_age_wall_s']
        if not pose_fresh and (self.gate.active is not None or self.results):
            self.fail('pose_stale')
            return
        if self.gate.active is None and not self.results:
            if now - self.started > self.cfg['startup_timeout_wall_s']:
                self.fail('startup_timeout')
                return
            if self.pose is None and now - self.last_initial > 1.0:
                self.publish_initial()
                self.last_initial = now
        if not self.nav_active and self.state_future is None and self.state_client.service_is_ready():
            self.state_future = self.state_client.call_async(GetState.Request())
            self.state_future.add_done_callback(self.on_nav_state)
        if self.gate.active is None and pose_fresh and self.client.server_is_ready() and self.nav_active:
            self.send_next()
        elif self.goal_started and now - self.goal_started > self.cfg['goal_timeout_wall_s']:
            self.fail('goal_timeout')

    def on_nav_state(self, future):
        try:
            self.nav_active = future.result().current_state.id == 3
        except Exception:
            self.nav_active = False
        self.state_future = None

    def publish_initial(self):
        p = PoseWithCovarianceStamped()
        p.header.frame_id = self.cfg['frame']
        p.header.stamp = self.get_clock().now().to_msg()
        x, y, a = self.cfg['initial_pose']
        p.pose.pose.position.x, p.pose.pose.position.y = float(x), float(y)
        p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        p.pose.covariance[0] = p.pose.covariance[7] = 0.01
        p.pose.covariance[35] = 0.01
        self.initial.publish(p)

    def send_next(self):
        index = self.gate.start_next()
        if index is None:
            self.finished = True
            return
        x, y, a = self.cfg['goals'][index]
        p = PoseStamped()
        p.header.frame_id = self.cfg['frame']
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        request = NavigateToPose.Goal()
        request.pose = p
        self.goal_started = time.monotonic()
        self.event('goal_sent', index=index, target=[x, y, a])
        self.client.send_goal_async(request).add_done_callback(self.accepted)

    def accepted(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.fail('goal_rejected')
                return
            self.goal_handle = handle
            self.event('goal_accepted', index=self.gate.active)
            handle.get_result_async().add_done_callback(self.completed)
        except Exception as e:
            self.fail(f'action_send_error: {e}')

    def completed(self, future):
        try:
            response = future.result()
            index = self.gate.active
            target = self.cfg['goals'][index]
            fresh = time.monotonic() - self.pose_received <= self.cfg['pose_max_age_wall_s']
            distance = math.hypot(self.pose[0] - target[0], self.pose[1] - target[1])
            row = {'index': index, 'target': target, 'action_status': response.status,
                   'pose_map_from_odom': self.pose[:], 'distance_m': distance, 'pose_fresh': fresh,
                   'wall_duration_s': time.monotonic() - self.goal_started,
                   'sim_s': self.sim_s(), 'truth_world': self.truth[:] if self.truth else None,
                   'truth_age_wall_s': time.monotonic()-self.truth_received if self.truth_received else None,
                   'truth_distance_m': math.hypot(self.truth[0] - target[0], self.truth[1] - target[1]) if self.truth else None}
            self.results.append(row)
            self.event('goal_result', **row)
            self.gate.complete(response.status == GoalStatus.STATUS_SUCCEEDED, distance, fresh)
            self.goal_handle = None
            self.goal_started = None
            if self.gate.done:
                self.event('mission_succeeded', completed=4)
                self.finished = True
        except Exception as e:
            self.fail(f'arrival_not_confirmed: {e}')

    def fail(self, reason):
        self.failure = reason
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
        self.event('mission_failed', reason=reason)
        self.finished = True

    def save(self):
        for name, header, rows in [
            ('odometry.csv', ['sim_s', 'goal_index', 'odom_x', 'odom_y', 'map_x', 'map_y', 'map_yaw', 'linear_m_s', 'angular_rad_s'], self.rows),
            ('truth.csv', ['sim_s', 'world_x', 'world_y', 'world_yaw'], self.truth_rows)]:
            with (self.out / name).open('w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(header)
                writer.writerows(rows)
        report = {'all_passed': self.gate.done and not self.failure, 'failure': self.failure,
                  'started_at_utc': self.started_utc,
                  'config': self.cfg, 'goals': self.results, 'odom_samples': len(self.rows),
                  'truth_samples': len(self.truth_rows), 'tf_lookups_unavailable': self.tf_failures,
                  'scope': 'Gazebo/ROS 2/Nav2; odometry transformed to map at acquisition timestamp; no physical hardware.'}
        (self.out / 'mission_result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        return report['all_passed']


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    parser.add_argument('--out', required=True)
    cfg_args, ros_args = parser.parse_known_args(args)
    cfg = yaml.safe_load(Path(cfg_args.config).read_text(encoding='utf-8'))
    out = Path(cfg_args.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=ros_args)
    node = Mission(cfg, out)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        # Permitir chegada das últimas amostras de odom após o terminal da ação.
        end = time.monotonic() + 1.0
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        passed = node.save()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if passed else 1
