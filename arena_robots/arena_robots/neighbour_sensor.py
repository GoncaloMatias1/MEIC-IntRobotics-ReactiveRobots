import rclpy
from std_msgs.msg import Float32MultiArray

MAX_RANGE = 4.0  # m: maximum distance to consider a sonar detection


class NeighbourSensor:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        name = self.robot.getName()
        step = int(self.robot.getBasicTimeStep())

        self.sonar = self.robot.getDevice('sonar_front')
        if self.sonar is None:
            raise RuntimeError(f'{name} is missing its front sonar device')
        self.sonar.enable(step)

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('neighbour_sensor', namespace=name)
        self.pub = self.node.create_publisher(
            Float32MultiArray, 'detections', 1)

    def step(self):
        msg = Float32MultiArray()
        msg.data = [float(self.sonar.getValue())]
        self.pub.publish(msg)
