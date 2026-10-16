import random
from random import uniform

from geometry_msgs.msg import Twist
import rclpy

WHEEL_RADIUS = 0.05   # m
TRACK = 0.18          # m, distance between the wheels
MAX_WHEEL_SPEED = 20.0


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
        self.node.declare_parameter('linear', 0.0)
        self.node.declare_parameter('angular', 0.0)

        seed_param = int(self.node.get_parameter('seed').value)
        if seed_param != 0:
            try:
                robot_num = int(name.split('_')[-1])
            except ValueError:
                robot_num = hash(name) % 1000
            rng = random.Random(seed_param * 1000 + robot_num)
            default_v = round(rng.uniform(0.40, 0.60), 3)
            default_w = round(rng.uniform(-0.50, 0.50), 3)
            if abs(default_w) < 0.15:
                default_w = 0.25 if default_w >= 0 else -0.25
        else:
            default_v = round(uniform(0.40, 0.60), 3)
            default_w = round(uniform(-0.50, 0.50), 3)
            if abs(default_w) < 0.15:
                default_w = 0.25 if default_w >= 0 else -0.25

        param_v = float(self.node.get_parameter('linear').value)
        param_w = float(self.node.get_parameter('angular').value)

        self.v = param_v if param_v != 0.0 else default_v
        self.w = param_w if param_w != 0.0 else default_w

        self.node.create_subscription(Twist, 'cmd_vel', self._on_cmd, 1)

    def _on_cmd(self, msg):
        if msg.linear.x > 0.0:
            self.v = msg.linear.x
        self.w = msg.angular.z

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)

        # differential-drive kinematics
        wl = (self.v - self.w * TRACK / 2.0) / WHEEL_RADIUS
        wr = (self.v + self.w * TRACK / 2.0) / WHEEL_RADIUS
        peak = max(abs(wl), abs(wr))
        if peak > MAX_WHEEL_SPEED:
            wl *= MAX_WHEEL_SPEED / peak
            wr *= MAX_WHEEL_SPEED / peak
        self.left.setVelocity(wl)
        self.right.setVelocity(wr)
