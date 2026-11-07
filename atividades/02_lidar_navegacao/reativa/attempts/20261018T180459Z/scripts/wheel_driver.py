"""Webots ROS plugin: wheel actuation and evaluation-only ground truth."""
import json
import math
import time
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String


class WheelDriver:
    def init(self, webots_node, properties):
        rclpy.init(args=None)
        self.node = rclpy.create_node('burger_wheel_interface')
        self.robot = webots_node.robot
        self.body = self.robot.getSelf()
        self.body.enableContactPointsTracking(int(self.robot.getBasicTimeStep()), True)
        self.left = self.robot.getDevice('left wheel motor')
        self.right = self.robot.getDevice('right wheel motor')
        for motor in (self.left, self.right):
            motor.setPosition(float('inf'))
            motor.setVelocity(0.0)
        self.v = self.w = 0.0
        self.last_cmd = None
        self.node.create_subscription(Twist, '/mestrado_desvio/cmd_vel', self.command, 10)
        self.truth = self.node.create_publisher(String, '/mestrado_desvio/ground_truth', 20)

    def command(self, msg):
        self.v, self.w = float(msg.linear.x), float(msg.angular.z)
        self.last_cmd = time.monotonic()

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        age = None if self.last_cmd is None else time.monotonic() - self.last_cmd
        v, w = (self.v, self.w) if age is not None and age < 0.5 else (0.0, 0.0)
        left, right = (v - 0.08*w)/0.033, (v + 0.08*w)/0.033
        self.left.setVelocity(left)
        self.right.setVelocity(right)
        position, orientation, velocity = self.body.getPosition(), self.body.getOrientation(), self.body.getVelocity()
        yaw = math.atan2(orientation[3], orientation[0])
        contacts = [{'point': list(c.point), 'node_id': c.node_id} for c in self.body.getContactPoints(True)]
        doc = {'t_sim': self.robot.getTime(), 'position': position, 'orientation_matrix': orientation, 'velocity_world': velocity,
               'x': position[0], 'y': position[1], 'yaw': yaw,
               'actual_v': velocity[0]*math.cos(yaw)+velocity[1]*math.sin(yaw), 'actual_w': velocity[5],
               'applied_v': v, 'applied_w': w, 'wheel_left_rad_s': left, 'wheel_right_rad_s': right,
               'command_age_wall_s': age, 'contacts': contacts, 'contact_total_count': len(contacts),
               'contact_obstacle_count': sum(c['point'][2] > 0.025 for c in contacts)}
        self.truth.publish(String(data=json.dumps(doc, allow_nan=False)))
