import rclpy
from geometry_msgs.msg import Twist
from random import uniform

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

        self.v = 0.75  # linear velocity  [m/s]
        self.w = uniform(-0.5, 0.5)  # angular velocity [rad/s]

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('two_wheel_driver', namespace=name)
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