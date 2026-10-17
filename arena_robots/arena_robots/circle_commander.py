import math
import random

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range

ROBOT_RADIUS = 0.1
PIVOT_DIST = 0.25


def get_robot_params(seed_val, n_robots=5):
    """Generate deterministic circular-motion parameters for each robot.

    Seed 0 intentionally produces a stable circular orbit for every robot, without
    introducing any randomness at startup. Seeded variants remain reproducible
    for experiments that need different but deterministic traces.
    """
    if seed_val == 0:
        params = {}
        for i in range(1, n_robots + 1):
            v = round(0.52 - 0.01 * (i - 1), 3)
            kappa = (1.0 + 0.05 * (i - 3)) / 3.0
            w = round(v * kappa, 4)
            params[f'robot_{i}'] = (v, w)
        return params

    rng = random.Random(seed_val)
    params = {}
    for i in range(1, n_robots + 1):
        name = f'robot_{i}'
        v = round(rng.uniform(0.40, 0.60), 3)
        w = round(rng.uniform(-0.50, 0.50), 3)
        if abs(w) < 0.15:
            w = 0.25 if w >= 0 else -0.25
        params[name] = (v, w)
    return params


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


def compute_sonar_cmd(
    distance: float,
    min_range: float,
    max_range: float,
    v_nom: float,
    w_nom: float,
    stop_dist: float,
    detect_range: float,
    max_w: float,
):
    """Compute angular velocity command from a single front sonar distance."""
    if (
        not math.isfinite(distance)
        or distance < min_range
        or distance >= detect_range
        or distance >= max_range
    ):
        return None

    if distance < stop_dist:
        # TOO CLOSE: collision escape threshold. Steer away using robot turn bias.
        return (max_w * 2.75) if w_nom >= 0 else (-max_w * 2.75)
    else:
        # FOLLOWING ZONE: detected neighbour in the front 100° cone.
        return w_nom


def compute_curve_following(target_bearing: float, min_dist: float, v_nom: float, max_w: float):
    """Return a curved, circular following command around a detected neighbour."""
    if not math.isfinite(target_bearing):
        return (max(0.15, v_nom * 0.5), 0.0)

    orbit_radius = max(0.75, min_dist)
    turn_sign = 1.0 if target_bearing >= 0.0 else -1.0
    if abs(target_bearing) < 0.1:
        turn_sign = 1.0

    angular = turn_sign * (v_nom / orbit_radius)
    angular = max(-2.75 * max_w, min(2.75 * max_w, angular))
    linear = max(0.15, v_nom * (0.35 + 0.65 * min(1.0, max(0.2, min_dist / 3.0))))
    return (linear, angular)


class CircleCommander(Node):
    def __init__(self):
        super().__init__('circle_commander')
        self.declare_parameter('linear', 0.75)         # m/s nominal linear speed
        self.declare_parameter('angular', 0.25)        # rad/s nominal angular speed / curvature
        self.declare_parameter('min_dist', 1.0)        # m: minimum safe distance (escape)
        self.declare_parameter('detect_range', 4.0)    # m: maximum detection range (up to 4m)
        self.declare_parameter('max_angular', 1.0)     # rad/s maximum angular speed
        self.declare_parameter('sensor_type', 'auto')  # 'lidar', 'sonar', or 'auto'
        self.declare_parameter('follow_gain', 6.0)     # 0.0 desliga o following
        self.declare_parameter('avoid', 1.0)           # 0.0 desliga as fugas

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

        sensor_type = self.get_parameter('sensor_type').value
        if sensor_type in ('lidar', 'auto'):
            self.sub_lidar = self.create_subscription(
                LaserScan, 'lidar_front', self.on_lidar, 1
            )
        if sensor_type in ('sonar', 'auto'):
            self.sub_sonar = self.create_subscription(
                Range, 'sonar_front', self.on_sonar, 1
            )

    def on_sonar(self, msg: Range):
        # Purely reactive sensory-motor mapping for single sonar
        v_nom = float(self.get_parameter('linear').value)
        w_nom = float(self.get_parameter('angular').value)
        stop_dist = float(self.get_parameter('min_dist').value)
        detect_range = float(self.get_parameter('detect_range').value)
        max_w = float(self.get_parameter('max_angular').value)

        angular_z = compute_sonar_cmd(
            msg.range,
            msg.min_range,
            msg.max_range,
            v_nom,
            w_nom,
            stop_dist,
            detect_range,
            max_w,
        )

        msg_cmd = Twist()
        if angular_z is None:
            # Idle: no obstacle or neighbour in range -> keep idle turning angle
            msg_cmd.linear.x = v_nom
            msg_cmd.angular.z = w_nom
        else:
            # Obstacle / neighbour detected: decelerate smoothly to prevent rushing into walls
            if msg.range < stop_dist:
                # Evasion mode: low linear speed to allow tight in-place turning
                msg_cmd.linear.x = max(0.08, v_nom * 0.25)
            else:
                # Following zone: adapt speed smoothly with distance while keeping a curved orbit.
                ratio = (msg.range - stop_dist) / max(0.01, detect_range - stop_dist)
                msg_cmd.linear.x = max(0.15, v_nom * (0.35 + 0.65 * ratio))
                orbit_radius = max(0.75, msg.range)
                msg_cmd.angular.z = math.copysign(
                    min(max_w, max(0.2, v_nom / orbit_radius)),
                    1.0 if w_nom >= 0 else -1.0,
                )
                return self.pub.publish(msg_cmd)
            msg_cmd.angular.z = float(angular_z)

        self.pub.publish(msg_cmd)

    def on_lidar(self, msg: LaserScan):
        # Purely reactive sensory-motor mapping: no memory, no internal state, no world model
        distances = msg.ranges
        if not distances or not math.isfinite(msg.angle_increment):
            return

        v_nom = float(self.get_parameter('linear').value)
        w_nom = float(self.get_parameter('angular').value)
        stop_dist = float(self.get_parameter('min_dist').value)
        detect_range = float(self.get_parameter('detect_range').value)
        max_w = float(self.get_parameter('max_angular').value)
        follow_gain = float(self.get_parameter('follow_gain').value)
        avoid = float(self.get_parameter('avoid').value) > 0.5

        valid_distances = [d for d in distances if math.isfinite(d)]
        target = find_compact_target(msg, detect_range)

        msg_cmd = Twist()
        msg_cmd.linear.x = v_nom
        if avoid and valid_distances and min(valid_distances) < PIVOT_DIST:
            idx = min(range(len(distances)), key=lambda i: distances[i])
            bearing = msg.angle_min + idx * msg.angle_increment
            msg_cmd.linear.x = 0.0
            msg_cmd.angular.z = -2.75 * max_w if bearing > 0 else 2.75 * max_w
        elif target is not None:
            min_dist, target_bearing = target
            if avoid and min_dist < stop_dist:
                # Too close: steer away from the neighbour
                msg_cmd.angular.z = (
                    -max_w * 2.75 if target_bearing > 0 else max_w * 2.75
                )
            elif follow_gain > 0.0:
                # Following: keep a curved circular trajectory around the detected neighbour
                curve_linear, curve_angular = compute_curve_following(
                    target_bearing, min_dist, v_nom, max_w
                )
                msg_cmd.linear.x = curve_linear
                msg_cmd.angular.z = curve_angular
            else:
                msg_cmd.angular.z = w_nom
        elif avoid and valid_distances:
            # Wide object (wall): steer away from the nearest return
            idx = min(range(len(distances)), key=lambda i: distances[i])
            obstacle_bearing = msg.angle_min + idx * msg.angle_increment
            msg_cmd.angular.z = -max_w if obstacle_bearing > 0 else max_w
        else:
            msg_cmd.angular.z = w_nom

        self.pub.publish(msg_cmd)


def main():
    rclpy.init()
    rclpy.spin(CircleCommander())


if __name__ == '__main__':
    main()
