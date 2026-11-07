"""Atividade 1: observa pose sem publicar comandos de movimento."""
import argparse
import csv
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['monotonic_s', 'x', 'y', 'theta', 'linear_velocity', 'angular_velocity'])
        node = Node('observador_pose')
        last_print = [0.0]

        def observe(pose):
            now = time.monotonic()
            writer.writerow([now, pose.x, pose.y, pose.theta,
                             pose.linear_velocity, pose.angular_velocity])
            handle.flush()
            if now - last_print[0] >= 1.0:
                node.get_logger().info(
                    f'x={pose.x:.4f}, y={pose.y:.4f}, theta={pose.theta:.4f} rad')
                last_print[0] = now

        subscription = node.create_subscription(Pose, 'turtle1/pose', observe, 10)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.destroy_subscription(subscription)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
