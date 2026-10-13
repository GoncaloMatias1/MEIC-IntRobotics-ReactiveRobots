import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray


class CircleCommander(Node):
    def __init__(self):
        super().__init__('circle_commander')
        self.declare_parameter('linear', 0.3)        # m/s nominal linear speed
        self.declare_parameter('angular', 0.5)       # rad/s nominal angular speed
        self.declare_parameter('min_dist', 0.6)      # m: minimum safe distance (stop threshold)
        self.declare_parameter('slow_dist', 1.2)     # m: distance to start decelerating
        self.declare_parameter('turn_gain', 2.0)     # steering gain towards detected bearing
        self.declare_parameter('max_angular', 2.5)   # rad/s maximum angular speed

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            Float32MultiArray, 'detections', self.on_detections, 1)

        self.detections = []
        self.last_detection_time = None
        self.create_timer(0.1, self.tick)

    def on_detections(self, msg: Float32MultiArray):
        if len(msg.data) >= 2:
            self.detections = [
                (msg.data[i], msg.data[i + 1])
                for i in range(0, len(msg.data), 2)
            ]
            self.last_detection_time = self.get_clock().now()
        else:
            self.detections = []

    def tick(self):
        msg = Twist()

        has_detection = False
        if self.detections and self.last_detection_time is not None:
            age = (self.get_clock().now() - self.last_detection_time).nanoseconds * 1e-9
            if age < 0.5:
                has_detection = True

        if has_detection:
            # Closest detection (detections are sorted by distance)
            closest_dist, closest_bearing = self.detections[0]

            min_dist = self.get_parameter('min_dist').value
            slow_dist = self.get_parameter('slow_dist').value
            v_nom = self.get_parameter('linear').value
            turn_gain = self.get_parameter('turn_gain').value
            max_w = self.get_parameter('max_angular').value

            # Weighted bearing for smooth orientation towards the detected obstacle
            weights = [max(0.0, slow_dist - d) for d, _ in self.detections]
            total_w = sum(weights)
            if total_w > 0:
                target_bearing = sum(w * b for w, (_, b) in zip(weights, self.detections)) / total_w
            else:
                target_bearing = closest_bearing

            # Steer in that direction
            target_w = max(-max_w, min(max_w, turn_gain * target_bearing))

            # Maintain constant speed until reaching the slow_dist zone,
            # then adjust velocity so it never gets closer than min_dist.
            if closest_dist >= slow_dist:
                target_v = v_nom
            elif closest_dist > min_dist:
                target_v = v_nom * (closest_dist - min_dist) / (slow_dist - min_dist)
            else:
                target_v = 0.0

            msg.linear.x = float(target_v)
            msg.angular.z = float(target_w)
        else:
            # When nothing is detected, go in circles with own speed and angle
            msg.linear.x = float(self.get_parameter('linear').value)
            msg.angular.z = float(self.get_parameter('angular').value)

        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(CircleCommander())


if __name__ == '__main__':
    main()