import math

import rclpy
from std_msgs.msg import Float32MultiArray

MAX_RANGE = 3.5  # m: maximum distance to consider a sonar detection

# Sonar sensors ordered from left to right with their respective angles (rad)
SONAR_CONFIG = [
    ('sonar_0', math.radians(75.0)),   # left
    ('sonar_1', math.radians(50.0)),   # front-left
    ('sonar_2', math.radians(25.0)),   # front-left-center
    ('sonar_3', math.radians(0.0)),    # front-center
    ('sonar_4', math.radians(-25.0)),  # front-right-center
    ('sonar_5', math.radians(-50.0)),  # front-right
    ('sonar_6', math.radians(-75.0)),  # right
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
        detections = []
        for dev, angle in self.sonars:
            dist = dev.getValue()
            if dist < MAX_RANGE:
                detections.append((dist, angle))

        # Sort by distance: closest detection first
        detections.sort()

        msg = Float32MultiArray()
        msg.data = [float(v) for d in detections for v in d]
        self.pub.publish(msg)