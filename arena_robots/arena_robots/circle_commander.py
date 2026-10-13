import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

# Sensor angular positions (rad) on the robot spanning 110° FOV: from left (+55°) to right (-55°)
SONAR_ANGLES = [
    math.radians(55.0),    # sonar_0 (left +55°)
    math.radians(36.67),   # sonar_1 (front-left +36.67°)
    math.radians(18.33),   # sonar_2 (front-left-center +18.33°)
    math.radians(0.0),     # sonar_3 (front-center 0°)
    math.radians(-18.33),  # sonar_4 (front-right-center -18.33°)
    math.radians(-36.67),  # sonar_5 (front-right -36.67°)
    math.radians(-55.0),   # sonar_6 (right -55°)
]


class CircleCommander(Node):
    def __init__(self):
        super().__init__('circle_commander')
        self.declare_parameter('linear', 0.5)        # m/s nominal linear speed
        self.declare_parameter('angular', 0.5)       # rad/s nominal angular speed
        self.declare_parameter('min_dist', 0.30)     # m: minimum safe distance (escape threshold)
        self.declare_parameter('slow_dist', 0.80)    # m: distance to start decelerating
        self.declare_parameter('detect_range', 4.0)  # m: maximum detection range (following zone up to 4m)
        self.declare_parameter('turn_gain', 3.5)     # steering gain towards detected bearing
        self.declare_parameter('max_angular', 3.5)   # rad/s maximum angular speed

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            Float32MultiArray, 'detections', self.on_sonar, 1)

    def on_sonar(self, msg: Float32MultiArray):
        # Purely reactive sensory-motor mapping: no memory, no internal state, no world model
        distances = msg.data
        if len(distances) < len(SONAR_ANGLES):
            return

        v_nom = float(self.get_parameter('linear').value)
        w_nom = float(self.get_parameter('angular').value)
        stop_dist = float(self.get_parameter('min_dist').value)
        slow_dist = float(self.get_parameter('slow_dist').value)
        detect_range = float(self.get_parameter('detect_range').value)
        turn_gain = float(self.get_parameter('turn_gain').value)
        max_w = float(self.get_parameter('max_angular').value)

        # Activations from current snapshot of 7 sonars
        activations = [max(0.0, detect_range - d) for d in distances]
        total_act = sum(activations)
        min_dist = min(distances)

        msg_cmd = Twist()
        if min_dist < stop_dist:
            # TOO CLOSE: Turn back from the obstacle at an angle to avoid back-and-forth oscillation
            target_bearing = (
                sum(act * ang for act, ang in zip(activations, SONAR_ANGLES)) / total_act
                if total_act > 0.0 else 0.0
            )

            # Turn away from obstacle bearing; if dead ahead, use robot's individual turn bias
            if target_bearing > 0.05:
                escape_w = -max_w      # obstacle on left -> turn right
            elif target_bearing < -0.05:
                escape_w = max_w       # obstacle on right -> turn left
            else:
                escape_w = max_w if w_nom >= 0 else -max_w

            # Reverse at an angle so the robot arcs back away sharply rather than oscillating
            escape_v = -0.15
            msg_cmd.linear.x = float(escape_v)
            msg_cmd.angular.z = float(escape_w)

        elif total_act > 0.0:
            # FOLLOWING ZONE: Turn reactively in the detected direction
            target_bearing = sum(act * ang for act, ang in zip(activations, SONAR_ANGLES)) / total_act
            target_w = max(-max_w, min(max_w, turn_gain * target_bearing))

            # Maintain constant speed when far; smoothly decelerate as it approaches stop_dist
            if min_dist >= slow_dist:
                target_v = v_nom
            else:
                target_v = v_nom * (min_dist - stop_dist) / (slow_dist - stop_dist)

            msg_cmd.linear.x = float(target_v)
            msg_cmd.angular.z = float(target_w)
        else:
            # FREE ZONE: Pure circular motion with own speed and angle
            msg_cmd.linear.x = v_nom
            msg_cmd.angular.z = w_nom

        self.pub.publish(msg_cmd)


def main():
    rclpy.init()
    rclpy.spin(CircleCommander())


if __name__ == '__main__':
    main()