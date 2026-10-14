import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

ROBOT_RADIUS = 0.1


def find_compact_target(scan, detect_range):
    if (
        not scan.ranges
        or not math.isfinite(scan.angle_min)
        or not math.isfinite(scan.angle_increment)
        or scan.angle_increment == 0.0
    ):
        return None

    angle_step = abs(scan.angle_increment)
    candidates = []
    run = []

    def add_candidate():
        if len(run) < 2:
            return

        distance = min(run)
        target_width = 2.0 * math.atan2(
            ROBOT_RADIUS, distance + ROBOT_RADIUS
        ) + 3.0 * angle_step
        measured_width = len(run) * angle_step
        if measured_width > target_width:
            return

        weights = [detect_range - value for value in run]
        first_index = run_start
        bearing = sum(
            weight * (
                scan.angle_min
                + (first_index + offset) * scan.angle_increment
            )
            for offset, weight in enumerate(weights)
        ) / sum(weights)
        candidates.append((distance, bearing))

    run_start = 0
    for index, distance in enumerate(scan.ranges):
        if (
            math.isfinite(distance)
            and scan.range_min <= distance < detect_range
        ):
            if run and abs(distance - run[-1]) > max(
                0.12, 0.1 * min(distance, run[-1])
            ):
                add_candidate()
                run.clear()
            if not run:
                run_start = index
            run.append(distance)
        else:
            add_candidate()
            run.clear()
    add_candidate()

    if not candidates:
        return None
    return min(candidates, key=lambda candidate: candidate[0])


class CircleCommander(Node):
    def __init__(self):
        super().__init__('circle_commander')
        self.declare_parameter('linear', 0.5)        # m/s nominal linear speed
        self.declare_parameter('angular', 0.5)       # rad/s nominal angular speed
        self.declare_parameter('min_dist', 0.30)     # m: minimum safe distance (escape threshold)
        self.declare_parameter('slow_dist', 1.20)    # m: distance to start decelerating
        self.declare_parameter('detect_range', 4.0)  # m: maximum detection range (following zone up to 4m)
        self.declare_parameter('turn_gain', 1.2)     # steering gain towards detected bearing
        self.declare_parameter('max_angular', 0.8)   # rad/s maximum angular speed

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            LaserScan, 'lidar_front', self.on_lidar, 1)

    def on_lidar(self, msg: LaserScan):
        # Purely reactive sensory-motor mapping: no memory, no internal state, no world model
        distances = msg.ranges
        if not distances or not math.isfinite(msg.angle_increment):
            return

        v_nom = float(self.get_parameter('linear').value)
        w_nom = float(self.get_parameter('angular').value)
        stop_dist = float(self.get_parameter('min_dist').value)
        slow_dist = float(self.get_parameter('slow_dist').value)
        detect_range = float(self.get_parameter('detect_range').value)
        turn_gain = float(self.get_parameter('turn_gain').value)
        max_w = float(self.get_parameter('max_angular').value)

        valid_distances = [d for d in distances if math.isfinite(d)]
        target = find_compact_target(msg, detect_range)

        msg_cmd = Twist()
        if target is not None:
            min_dist, target_bearing = target
            follow_w = max(-max_w, min(max_w, turn_gain * target_bearing))

            # Blend from following toward steering away as the neighbour gets close.
            if target_bearing > 0.02:
                escape_w = -max_w
            elif target_bearing < -0.02:
                escape_w = max_w
            else:
                escape_w = 0.0

            avoid_weight = max(
                0.0,
                min(1.0, (slow_dist - min_dist) / (slow_dist - stop_dist)),
            )
            msg_cmd.angular.z = (
                (1.0 - avoid_weight) * follow_w + avoid_weight * escape_w
            )

            if min_dist >= stop_dist:
                speed_factor = 0.25 + 0.75 * min(
                    1.0, (min_dist - stop_dist) / (slow_dist - stop_dist)
                )
                msg_cmd.linear.x = float(v_nom * speed_factor)
            else:
                close_weight = max(
                    0.0, min(1.0, (stop_dist - min_dist) / stop_dist)
                )
                msg_cmd.linear.x = float(
                    0.25 * v_nom * (1.0 - close_weight) - 0.20 * close_weight
                )
        elif valid_distances and min(valid_distances) < slow_dist:
            # Broad returns are obstacles such as the arena wall, not neighbours.
            min_dist = min(valid_distances)
            obstacle_weights = [
                max(0.0, slow_dist - distance)
                if math.isfinite(distance) else 0.0
                for distance in distances
            ]
            total_weight = sum(obstacle_weights)
            obstacle_bearing = sum(
                weight * (msg.angle_min + index * msg.angle_increment)
                for index, weight in enumerate(obstacle_weights)
            ) / total_weight if total_weight > 0.0 else 0.0
            avoid_weight = max(
                0.0,
                min(1.0, (slow_dist - min_dist) / (slow_dist - stop_dist)),
            )
            if obstacle_bearing > 0.02:
                escape_w = -max_w
            elif obstacle_bearing < -0.02:
                escape_w = max_w
            else:
                escape_w = max_w if w_nom >= 0 else -max_w
            msg_cmd.angular.z = float(
                (1.0 - avoid_weight) * w_nom + avoid_weight * escape_w
            )
            if min_dist >= stop_dist:
                speed_factor = 0.25 + 0.75 * min(
                    1.0, (min_dist - stop_dist) / (slow_dist - stop_dist)
                )
                msg_cmd.linear.x = float(v_nom * speed_factor)
            else:
                close_weight = max(
                    0.0, min(1.0, (stop_dist - min_dist) / stop_dist)
                )
                msg_cmd.linear.x = float(
                    0.25 * v_nom * (1.0 - close_weight) - 0.20 * close_weight
                )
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
