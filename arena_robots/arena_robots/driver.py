import random
from random import uniform

from geometry_msgs.msg import Twist
import rclpy

WHEEL_RADIUS = 0.05   # m
TRACK = 0.18          # m, distance between the wheels


class TwoWheelDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        name = self.robot.getName()  # e.g. "robot_3"

        self.left = self.robot.getDevice('left wheel motor')
        self.right = self.robot.getDevice('right wheel motor')
        for motor in (self.left, self.right):
            motor.setPosition(float('inf'))  # velocity-control mode
            motor.setVelocity(0.0)

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('two_wheel_driver', namespace=name)

        self.node.declare_parameter('seed', 0)
        seed_param = int(self.node.get_parameter('seed').value)
        if seed_param != 0:
            try:
                robot_num = int(name.split('_')[-1])
            except ValueError:
                robot_num = hash(name) % 1000
            random.seed(seed_param * 1000 + robot_num)

        self.v = 0.75  # linear velocity  [m/s]
        self.w = uniform(-0.5, 0.5)  # angular velocity [rad/s]

        self.node.create_subscription(Twist, 'cmd_vel', self._on_cmd, 1)

    def _on_cmd(self, msg):
        self.w = msg.angular.z

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)

        # differential-drive kinematics
        wl = (self.v - self.w * TRACK / 2.0) / WHEEL_RADIUS
        wr = (self.v + self.w * TRACK / 2.0) / WHEEL_RADIUS
        self.left.setVelocity(wl)
        self.right.setVelocity(wr)
