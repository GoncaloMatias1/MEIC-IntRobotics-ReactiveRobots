import math

import rclpy
from std_msgs.msg import Float32MultiArray

MAX_RANGE = 4.0  # m: maximum distance to consider a sonar detection

# Sonar sensors ordered from left to right spanning 110° FOV (-55° to +55°)
SONAR_CONFIG = [
    ('sonar_0', math.radians(55.0)),    # left (+55°)
    ('sonar_1', math.radians(36.67)),   # front-left (+36.67°)
    ('sonar_2', math.radians(18.33)),   # front-left-center (+18.33°)
    ('sonar_3', math.radians(0.0)),     # front-center (0°)
    ('sonar_4', math.radians(-18.33)),  # front-right-center (-18.33°)
    ('sonar_5', math.radians(-36.67)),  # front-right (-36.67°)
    ('sonar_6', math.radians(-55.0)),   # right (-55°)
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