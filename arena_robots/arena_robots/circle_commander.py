import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CircleCommander(Node):
    def __init__(self):
        super().__init__('circle_commander')
        self.declare_parameter('linear', 0.3)    # m/s
        self.declare_parameter('angular', 0.5)   # rad/s
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_timer(0.1, self.tick)

    def tick(self):
        msg = Twist()
        msg.linear.x = self.get_parameter('linear').value
        msg.angular.z = self.get_parameter('angular').value
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(CircleCommander())


if __name__ == '__main__':
    main()