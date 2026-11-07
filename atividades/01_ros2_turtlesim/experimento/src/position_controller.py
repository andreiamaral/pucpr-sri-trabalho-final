"""Atividades 1/2: quadrado e posição com realimentação da pose do turtlesim.

Ganhos, limites e tolerâncias são escolhas deste laboratório, não requisitos
do enunciado. O controlador é restrito à simulação e não é certificado para robôs.
"""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Controller(Node):
    def __init__(self):
        super().__init__('controlador_posicao')
        self.pose = None
        self.last_pose_time = None
        self.publisher = self.create_publisher(Twist, 'turtle1/cmd_vel', 10)
        self.subscription = self.create_subscription(Pose, 'turtle1/pose', self.observe, 10)
        self.commands = []

    def observe(self, pose):
        self.pose = pose
        self.last_pose_time = time.monotonic()

    def command(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.publisher.publish(msg)
        self.commands.append({'at': time.monotonic(), 'linear': linear, 'angular': angular})

    def pose_dict(self):
        return None if self.pose is None else {
            'x': self.pose.x, 'y': self.pose.y, 'theta': self.pose.theta,
            'linear_velocity': self.pose.linear_velocity,
            'angular_velocity': self.pose.angular_velocity}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['square', 'target'], required=True)
    parser.add_argument('--x', type=float, default=2.0)
    parser.add_argument('--y', type=float, default=8.0)
    parser.add_argument('--side', type=float, default=2.0)
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--pose-timeout', type=float, default=1.0)
    parser.add_argument('--output', required=True)
    args, ros_args = parser.parse_known_args()
    if not all(math.isfinite(v) for v in [args.x, args.y, args.side, args.timeout, args.pose_timeout]):
        parser.error('Todos os parâmetros numéricos devem ser finitos.')
    if args.side <= 0 or args.timeout <= 0 or args.pose_timeout <= 0:
        parser.error('Lado e tempos devem ser positivos.')
    rclpy.init(args=ros_args)
    node = Controller()
    result = {'mode': args.mode, 'status': 'error', 'waypoints': [],
              'criteria': {'position_tolerance': 0.05, 'max_linear_velocity': 2.0,
                           'max_angular_velocity': 3.0, 'heading_gate_rad': 0.08,
                           'pose_timeout_s': args.pose_timeout, 'deadline_s': args.timeout}}
    started = time.monotonic()
    exit_code = 1
    try:
        # Discovery wait is distinct from the movement deadline.
        while node.pose is None and time.monotonic() - started < 5.0:
            rclpy.spin_once(node, timeout_sec=0.02)
        if node.pose is None:
            result['status'] = 'pose_unavailable'
            return_code = 2
        else:
            result['initial_pose'] = node.pose_dict()
            if args.mode == 'square':
                x0, y0 = node.pose.x, node.pose.y
                targets = [(x0 + args.side, y0), (x0 + args.side, y0 + args.side),
                           (x0, y0 + args.side), (x0, y0)]
            else:
                targets = [(args.x, args.y)]
            # Turtlesim walls lie near 0 and 11.09. Keep a generous margin.
            if any(not (0.5 <= x <= 10.5 and 0.5 <= y <= 10.5) for x, y in targets):
                raise ValueError('Alvos fora da área segura da simulação [0.5,10.5].')
            result['targets'] = targets
            movement_start = time.monotonic()
            result['status'] = 'running'
            for index, (x, y) in enumerate(targets):
                while True:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    now = time.monotonic()
                    if now - node.last_pose_time > args.pose_timeout:
                        result['status'] = 'pose_stale'
                        break
                    if now - movement_start >= args.timeout:
                        result['status'] = 'timeout'
                        break
                    dx, dy = x - node.pose.x, y - node.pose.y
                    distance = math.hypot(dx, dy)
                    if distance <= 0.05:
                        node.command()
                        result['waypoints'].append({'index': index + 1, 'target': [x, y],
                            'error': distance, 'pose': node.pose_dict(),
                            'elapsed_s': now - movement_start})
                        node.get_logger().info(f'Alvo {index+1}: erro={distance:.5f}')
                        break
                    heading = normalize_angle(math.atan2(dy, dx) - node.pose.theta)
                    angular = max(-3.0, min(3.0, 6.0 * heading))
                    linear = min(2.0, 1.5 * distance) if abs(heading) <= 0.08 else 0.0
                    node.command(linear, angular)
                if result['status'] != 'running':
                    break
            if result['status'] == 'running':
                result['status'] = 'completed'
            return_code = 0 if result['status'] == 'completed' else 2
        exit_code = return_code
    except KeyboardInterrupt:
        result['status'] = 'interrupted'
        exit_code = 130
    except Exception as error:
        result['status'] = 'error'
        result['error'] = str(error)
    finally:
        # Repeat zero commands while the process is alive; independent observer
        # verifies actual stationary pose after completion and timeout.
        stop_start = time.monotonic()
        while rclpy.ok() and time.monotonic() - stop_start < 0.6:
            node.command()
            rclpy.spin_once(node, timeout_sec=0.02)
        result['final_pose'] = node.pose_dict()
        result['duration_s'] = time.monotonic() - started
        result['commands'] = node.commands
        result['stop_zero_commands'] = sum(1 for c in node.commands
            if c['at'] >= stop_start and c['linear'] == 0 and c['angular'] == 0)
        Path(args.output).write_text(json.dumps(result, indent=2), encoding='utf-8')
        node.get_logger().info(f"Encerramento: {result['status']}; comandos zero={result['stop_zero_commands']}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
