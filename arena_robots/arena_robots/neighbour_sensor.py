import rclpy
from std_msgs.msg import Float32MultiArray

MAX_RANGE = 4.0  # m: maximum distance represented in the scan


class NeighbourSensor:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        name = self.robot.getName()
        step = int(self.robot.getBasicTimeStep())

        self.lidar = self.robot.getDevice('lidar_front')
        if self.lidar is None:
            raise RuntimeError(f'{name} is missing its front lidar device')
        self.lidar.enable(step)

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('neighbour_sensor', namespace=name)
        self.pub = self.node.create_publisher(
            Float32MultiArray, 'detections', 1)

    def step(self):
        msg = Float32MultiArray()
        msg.data = [
            min(float(distance), MAX_RANGE)
            for distance in self.lidar.getRangeImage()
        ]
        self.pub.publish(msg)
