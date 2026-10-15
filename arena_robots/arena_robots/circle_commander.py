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
        self.declare_parameter('linear', 0.75)        # m/s nominal linear speed
        self.declare_parameter('min_dist', 1.0)     # m: minimum safe distance (escape threshold)
        self.declare_parameter('detect_range', 4.0)  # m: maximum detection range (following zone up to 4m)
        self.declare_parameter('max_angular', 1.0)   # rad/s maximum angular speed

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            LaserScan, 'lidar_front', self.on_lidar, 1)

    def on_lidar(self, msg: LaserScan):
        # Purely reactive sensory-motor mapping: no memory, no internal state, no world model
        distances = msg.ranges
        if not distances or not math.isfinite(msg.angle_increment):
            return

        v_nom = float(self.get_parameter('linear').value)
        stop_dist = float(self.get_parameter('min_dist').value)
        detect_range = float(self.get_parameter('detect_range').value)
        max_w = float(self.get_parameter('max_angular').value)

        valid_distances = [d for d in distances if math.isfinite(d)]
        target = find_compact_target(msg, detect_range)

        msg_cmd = Twist()
        if target is not None:
            min_dist, target_bearing = target
            if min_dist < stop_dist:
                # Blend from following toward steering away as the neighbour gets close.
                if target_bearing > 0:
                    escape_w = -max_w * 2.75
                else:
                    escape_w = max_w * 2.75
                
                msg_cmd.angular.z = escape_w
            
            else:
                follow_w = 3 * v_nom * math.sin(target_bearing) / (min_dist / 2)
                msg_cmd.angular.z = follow_w
                        
        elif valid_distances:
            min_distance_idx = min(range(len(distances)), key=lambda i: distances[i])
            obstacle_bearing = msg.angle_min + min_distance_idx * msg.angle_increment
            if obstacle_bearing > 0:
                escape_w = -max_w
            else:
                escape_w = max_w
            msg_cmd.angular.z = escape_w
                        
        else:
            #msg_cmd.angular.z = 0.5 #arena becomes less chaotic with default angular velocity
            return

        self.pub.publish(msg_cmd)


def main():
    rclpy.init()
    rclpy.spin(CircleCommander())


if __name__ == '__main__':
    main()
