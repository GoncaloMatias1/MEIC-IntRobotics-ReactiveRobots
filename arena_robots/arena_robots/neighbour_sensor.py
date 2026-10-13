import math

import rclpy
from std_msgs.msg import Float32MultiArray

MAX_RANGE = 4.0  # m: maximum distance to consider a sonar detection

# Sonar sensors ordered from left to right spanning 100° FOV (-37.5° to +37.5°)
SONAR_CONFIG = [
    ('sonar_0', math.radians(37.5)),    # left
    ('sonar_1', math.radians(25.0)),
    ('sonar_2', math.radians(12.5)),
    ('sonar_3', math.radians(0.0)),     # front-center
    ('sonar_4', math.radians(-12.5)),
    ('sonar_5', math.radians(-25.0)),
    ('sonar_6', math.radians(-37.5)),   # right
]


class NeighbourSensor:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        name = self.robot.getName()
        step = int(self.robot.getBasicTimeStep())

        self.sonars = []
        for dev_name, angle in SONAR_CONFIG:
            dev = self.robot.getDevice(dev_name)
            if dev is not None:
                dev.enable(step)
                self.sonars.append((dev, angle))

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('neighbour_sensor', namespace=name)
        self.pub = self.node.create_publisher(
            Float32MultiArray, 'detections', 1)

    def step(self):
        msg = Float32MultiArray()
        msg.data = [float(dev.getValue()) for dev, _ in self.sonars]
        self.pub.publish(msg)
