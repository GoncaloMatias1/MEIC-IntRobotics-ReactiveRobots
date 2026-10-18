import math
import random

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range

ROBOT_RADIUS = 0.1
PIVOT_DIST = 0.25
RING_RADIUS = 3.0


def parse_range(val):
    """
    Parse a range specification into a tuple (min_val, max_val).

    Supports:
      - None or empty string -> None
      - float or int -> (float(val), float(val))
      - "[0.4, 0.6]", "0.4, 0.6", "0.4,0.6", "0.4:0.6" -> (0.4, 0.6)
      - "0.5" -> (0.5, 0.5)
    """
    if val is None:
        return None
    if isinstance(val, (int, float)):
        return (float(val), float(val))
    val_str = str(val).strip()
    if not val_str:
        return None
    cleaned = val_str.strip('[]() ')
    parts = [p.strip() for p in cleaned.replace(':', ',').split(',') if p.strip()]
    if len(parts) == 1:
        v = float(parts[0])
        return (v, v)
    elif len(parts) == 2:
        return (float(parts[0]), float(parts[1]))
    else:
        raise ValueError(f"Cannot parse range from '{val}'")


def get_robot_params(
    seed_val=0,
    n_robots=5,
    linear=None,
    angular=None,
    linear_range=None,
    angular_range=None,
):
    """Generate (linear_velocity, idle_angular_velocity) per robot based on seed and ranges."""
    v_rng = parse_range(linear_range) if linear_range else parse_range(linear)
    w_rng = parse_range(angular_range) if angular_range else parse_range(angular)

    rng_v = random.Random(seed_val if seed_val != 0 else None)
    rng_w = random.Random((seed_val + 1000) if seed_val != 0 else None)

    params = {}
    for i in range(1, n_robots + 1):
        name = f'robot_{i}'

        if v_rng is not None:
            if v_rng[0] == v_rng[1]:
                v = v_rng[0]
            else:
                v = round(rng_v.uniform(v_rng[0], v_rng[1]), 4)
        else:
            if seed_val == 0:
                v = 0.5
            else:
                v = round(rng_v.uniform(0.40, 0.60), 3)

        if w_rng is not None:
            if w_rng[0] == w_rng[1]:
                w = w_rng[0]
            else:
                w = round(rng_w.uniform(w_rng[0], w_rng[1]), 4)
        else:
            if seed_val == 0:
                kappa = v / RING_RADIUS
                w = round(v * kappa, 4)
            else:
                w = round(rng_w.uniform(-0.50, 0.50), 3)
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
        self.declare_parameter('sensor_noise', 0.0)    # simulation sensor noise level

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
                # Following zone: adapt speed smoothly with distance
                ratio = (msg.range - stop_dist) / max(0.01, detect_range - stop_dist)
                msg_cmd.linear.x = max(0.15, v_nom * (0.35 + 0.65 * ratio))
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
                # Following: turn towards the nearest neighbour
                w_follow = follow_gain * v_nom * math.sin(target_bearing) / min_dist
                msg_cmd.angular.z = max(-2.75 * max_w, min(2.75 * max_w, w_follow))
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
