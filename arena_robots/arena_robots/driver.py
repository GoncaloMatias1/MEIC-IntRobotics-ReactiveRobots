import rclpy
from geometry_msgs.msg import Twist

WHEEL_RADIUS = 0.05   # m
TRACK = 0.18          # m, distance between the wheels
MAX_WHEEL_SPEED = 20.0  # rad/s, same as maxVelocity in the PROTO


class TwoWheelDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        name = self.robot.getName()  # e.g. "robot_3"

        self.left = self.robot.getDevice('left wheel motor')
        self.right = self.robot.getDevice('right wheel motor')
        for motor in (self.left, self.right):
            motor.setPosition(float('inf'))  # velocity-control mode
            motor.setVelocity(0.0)

        self.v = 0.0  # linear velocity  [m/s]
        self.w = 0.0  # angular velocity [rad/s]

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('two_wheel_driver', namespace=name)
        self.node.create_subscription(Twist, 'cmd_vel', self._on_cmd, 1)

    def _on_cmd(self, msg):
        self.v = msg.linear.x
        self.w = msg.angular.z

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)

        # differential-drive kinematics
        wl = (self.v - self.w * TRACK / 2.0) / WHEEL_RADIUS
        wr = (self.v + self.w * TRACK / 2.0) / WHEEL_RADIUS
        wl = max(-MAX_WHEEL_SPEED, min(MAX_WHEEL_SPEED, wl))
        wr = max(-MAX_WHEEL_SPEED, min(MAX_WHEEL_SPEED, wr))
        self.left.setVelocity(wl)
        self.right.setVelocity(wr)