import math

import rclpy
from std_msgs.msg import Float32MultiArray

MAX_RANGE = 4.0                 # m
HALF_FOV = math.radians(50.0)   # 100° no total


class NeighbourSensor:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        name = self.robot.getName()
        step = int(self.robot.getBasicTimeStep())

        self.camera = self.robot.getDevice('camera')
        self.camera.enable(step)
        self.camera.recognitionEnable(step)

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('neighbour_sensor', namespace=name)
        self.pub = self.node.create_publisher(
            Float32MultiArray, 'detections', 1)

    def step(self):
        detections = []
        for obj in self.camera.getRecognitionObjects():
            pos = (obj.getPosition() if hasattr(obj, 'getPosition')
                   else obj.position)
            x, y = pos[0], pos[1]
            dist = math.hypot(x, y)
            bearing = math.atan2(y, x)   # > 0 = vizinho à esquerda
            if dist <= MAX_RANGE and abs(bearing) <= HALF_FOV:
                detections.append((dist, bearing))
        detections.sort()                # o mais próximo primeiro

        msg = Float32MultiArray()
        msg.data = [float(v) for d in detections for v in d]
        self.pub.publish(msg)