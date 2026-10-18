import csv
from datetime import datetime
import json
import math
import os
import sys
from typing import Any, Dict, List

from arena_robots.metrics_calculator import (
    CollisionTracker,
    compute_milling_order,
    compute_nearest_neighbour_distances,
    compute_pairwise_distances,
    compute_polarization,
)
import rclpy
from rclpy.node import Node

# Setup Webots library paths if needed
_lib_controller = 'libController.so' if sys.platform.startswith('linux') else 'Controller.dll'


def _is_valid_webots_home(path: str) -> bool:
    if not path or not os.path.isdir(path):
        return False
    return os.path.isfile(os.path.join(path, 'lib', 'controller', _lib_controller))


webots_home = os.environ.get('WEBOTS_HOME')
if not _is_valid_webots_home(webots_home):
    for default_path in [
        '/usr/local/webots',
        '/snap/webots/current/usr/share/webots',
        'C:\\Program Files\\Webots',
        '/mnt/c/Program Files/Webots',
    ]:
        if _is_valid_webots_home(default_path):
            os.environ['WEBOTS_HOME'] = default_path
            webots_home = default_path
            break

if webots_home:
    python_lib = os.path.join(webots_home, 'lib', 'controller', 'python')
    if os.path.isdir(python_lib):
        if sys.platform.startswith('linux'):
            sys.path = [p for p in sys.path if not (p.startswith('/mnt/') and 'Webots' in p)]
        if python_lib not in sys.path:
            sys.path.insert(0, python_lib)


class MetricsRecorder(Node):
    """Supervisor-based non-intrusive metrics recorder node for multi-robot experiments."""

    def __init__(self):
        super().__init__('metrics_recorder')

        self.declare_parameter('duration', 60.0)
        self.declare_parameter('warmup', 5.0)
        self.declare_parameter('sample_rate', 10.0)
        self.declare_parameter('results_dir', 'experiment_results')
        self.declare_parameter('experiment_name', 'experiment')
        self.declare_parameter('n_robots', 5)
        self.declare_parameter('webots_ip', '127.0.0.1')
        self.declare_parameter('auto_shutdown', False)
        self.declare_parameter('sensor_noise', 0.0)
        self.declare_parameter('seed', 0)
        self.declare_parameter('follow_intensity', 1.0)
        self.declare_parameter('linear_param', '')
        self.declare_parameter('angular_param', '')

        self.duration = float(self.get_parameter('duration').value)
        self.warmup = float(self.get_parameter('warmup').value)
        self.sample_rate = float(self.get_parameter('sample_rate').value)
        self.results_dir = str(self.get_parameter('results_dir').value)
        self.experiment_name = str(self.get_parameter('experiment_name').value)
        self.n_robots = int(self.get_parameter('n_robots').value)
        self.webots_ip = str(self.get_parameter('webots_ip').value)
        self.auto_shutdown = bool(self.get_parameter('auto_shutdown').value)
        self.sensor_noise = float(self.get_parameter('sensor_noise').value)
        self.seed = int(self.get_parameter('seed').value)
        self.follow_intensity = float(self.get_parameter('follow_intensity').value)
        self.linear_param = str(self.get_parameter('linear_param').value)
        self.angular_param = str(self.get_parameter('angular_param').value)

        self.supervisor = None
        self.is_finished = False

        # Set environment for Webots Supervisor connection
        os.environ['WEBOTS_ROBOT_NAME'] = 'metrics_supervisor'
        if self.webots_ip:
            os.environ['WEBOTS_CONTROLLER_URL'] = (
                f'tcp://{self.webots_ip}:1234/metrics_supervisor'
            )

        try:
            from controller import Supervisor
            self.supervisor = Supervisor()
            self.timestep = int(self.supervisor.getBasicTimeStep())
            # Ensure asynchronous execution so supervisor never blocks the physics clock
            self_node = self.supervisor.getSelf()
            if self_node:
                sync_field = self_node.getField('synchronization')
                if sync_field and sync_field.getSFBool():
                    sync_field.setSFBool(False)
            self.supervisor.step(self.timestep)
        except Exception as e:
            self.get_logger().error(f'Could not initialize Webots Supervisor: {e}')
            return

        self.robot_nodes = self._discover_robots()
        self.get_logger().info(
            f'MetricsRecorder initialized for {len(self.robot_nodes)} robots. '
            f'Duration: {self.duration}s (warmup: {self.warmup}s).'
        )

        self.collision_tracker = CollisionTracker(
            robot_collision_threshold=0.20,
            separation_threshold=0.25,
            wall_collision_threshold=9.90,
        )

        self.records: List[Dict[str, Any]] = []
        self.start_sim_time: float = 0.0
        self.is_finished = False

        timer_period = 1.0 / self.sample_rate
        self.timer = self.create_timer(timer_period, self._sample_metrics)

    def _discover_robots(self) -> Dict[str, Any]:
        """Find robot nodes in the Webots world tree."""
        robots = {}
        for i in range(1, self.n_robots + 1):
            name = f'robot_{i}'
            node = self.supervisor.getFromDef(f'ROBOT_{i}')
            if not node:
                node = self.supervisor.getFromDef(name)
            if node:
                robots[name] = node

        # If DEF matching was incomplete, search children
        if len(robots) < self.n_robots:
            root = self.supervisor.getRoot()
            children = root.getField('children')
            for idx in range(children.getCount()):
                child = children.getMFNode(idx)
                name_field = child.getField('name')
                if name_field:
                    cname = name_field.getSFString()
                    if cname.startswith('robot_') and cname not in robots:
                        robots[cname] = child

        return robots

    def _sample_metrics(self):
        if not self.supervisor or self.is_finished:
            return

        if self.supervisor.step(self.timestep) == -1:
            return

        sim_time = self.supervisor.getTime()
        if not self.records:
            self.start_sim_time = sim_time

        elapsed = sim_time - self.start_sim_time

        # Check if duration is exceeded
        if self.duration > 0 and elapsed >= self.duration:
            self.finish_and_save()
            return

        positions = []
        velocities = []
        angular_velocities = []

        for i in range(1, self.n_robots + 1):
            name = f'robot_{i}'
            node = self.robot_nodes.get(name)
            if node:
                pos = node.getPosition()
                vel = node.getVelocity()
                positions.append((pos[0], pos[1]))
                velocities.append((vel[0], vel[1]))
                angular_velocities.append(vel[5])
            else:
                positions.append((0.0, 0.0))
                velocities.append((0.0, 0.0))
                angular_velocities.append(0.0)

        # Compute collective metrics
        pairwise = compute_pairwise_distances(positions)
        min_distance = min(pairwise) if pairwise else float('inf')
        nnds = compute_nearest_neighbour_distances(positions)
        mean_nnd = sum(nnds) / len(nnds) if nnds else 0.0

        new_robot_colls, new_wall_colls = self.collision_tracker.update(positions)
        polarization = compute_polarization(velocities)
        milling = compute_milling_order(positions, velocities)

        mean_speed = sum(math.hypot(vx, vy) for vx, vy in velocities) / len(velocities)
        control_effort = sum(w ** 2 for w in angular_velocities) / len(angular_velocities)
        in_danger = 1 if min_distance < 0.50 else 0

        record = {
            'sim_time': round(sim_time, 3),
            'elapsed': round(elapsed, 3),
            'is_warmup': elapsed < self.warmup,
            'min_distance': round(min_distance, 4),
            'mean_nnd': round(mean_nnd, 4),
            'polarization': round(polarization, 4),
            'milling_order': round(milling, 4),
            'mean_speed': round(mean_speed, 4),
            'control_effort': round(control_effort, 4),
            'in_danger': in_danger,
            'new_robot_collisions': new_robot_colls,
            'new_wall_collisions': new_wall_colls,
            'total_robot_collisions': self.collision_tracker.total_robot_collisions,
            'total_wall_collisions': self.collision_tracker.total_wall_collisions,
        }

        # Store individual positions and speeds
        for i, ((x, y), (vx, vy)) in enumerate(zip(positions, velocities), 1):
            record[f'r{i}_x'] = round(x, 3)
            record[f'r{i}_y'] = round(y, 3)
            record[f'r{i}_speed'] = round(math.hypot(vx, vy), 3)

        self.records.append(record)

    def finish_and_save(self):
        """Aggregate post-warmup statistics, save to disk, and exit cleanly."""
        if self.is_finished:
            return
        self.is_finished = True

        if hasattr(self, 'timer') and self.timer is not None:
            self.timer.cancel()

        os.makedirs(self.results_dir, exist_ok=True)
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')

        # Filter out warmup samples for summary statistics
        valid_records = [r for r in self.records if not r['is_warmup']]
        if not valid_records:
            valid_records = self.records

        summary = self._compute_summary(valid_records, timestamp)

        csv_file = os.path.join(
            self.results_dir, f'timeseries_{self.experiment_name}_{timestamp}.csv'
        )
        json_file = os.path.join(
            self.results_dir, f'summary_{self.experiment_name}_{timestamp}.json'
        )

        self._write_csv(csv_file)
        with open(json_file, 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2)

        self.get_logger().info('=' * 65)
        self.get_logger().info(f'[EXPERIMENT COMPLETED]: {self.experiment_name}')
        self.get_logger().info(f'Evaluation Time: {summary["evaluation_duration_sec"]}s')
        self.get_logger().info(
            f'Robot Collisions: {summary["total_robot_collisions"]} | '
            f'Wall Collisions: {summary["total_wall_collisions"]}'
        )
        self.get_logger().info(f'Min Distance: {summary["min_distance_overall"]} m')
        self.get_logger().info(f'Mean Milling Order: {summary["mean_milling_order"]}')
        self.get_logger().info(f'Mean Polarization: {summary["mean_polarization"]}')
        self.get_logger().info(f'Mean Control Effort: {summary["mean_control_effort"]}')
        self.get_logger().info(f'Summary JSON: {json_file}')
        self.get_logger().info(f'Time-Series CSV: {csv_file}')
        self.get_logger().info('=' * 65)

        if self.auto_shutdown:
            self.get_logger().info('Auto-shutdown enabled: quitting simulation...')
            if self.supervisor:
                try:
                    self.supervisor.simulationQuit(0)
                except Exception as e:
                    self.get_logger().warn(f'Error during simulationQuit: {e}')
            try:
                rclpy.shutdown()
            except Exception:
                pass
            sys.exit(0)
        else:
            self.get_logger().info(
                'Metrics recording finished and saved to disk. '
                'Simulation will continue running without collecting more metrics.'
            )

    def _compute_summary(
        self, records: List[Dict[str, Any]], timestamp: str
    ) -> Dict[str, Any]:
        n = len(records)
        if n == 0:
            return {'error': 'No data recorded'}

        min_dist_overall = min(r['min_distance'] for r in records)
        danger_count = sum(r['in_danger'] for r in records)

        def mean(key):
            return round(sum(r[key] for r in records) / n, 4)

        def std(key, m):
            return round(math.sqrt(sum((r[key] - m) ** 2 for r in records) / n), 4)

        mean_pol = mean('polarization')
        mean_mill = mean('milling_order')
        mean_nnd = mean('mean_nnd')
        mean_effort = mean('control_effort')
        mean_spd = mean('mean_speed')

        return {
            'experiment_name': self.experiment_name,
            'timestamp': timestamp,
            'total_samples': n,
            'n_robots': self.n_robots,
            'seed': self.seed,
            'sensor_noise': self.sensor_noise,
            'follow_intensity': self.follow_intensity,
            'linear_param': self.linear_param,
            'angular_param': self.angular_param,
            'evaluation_duration_sec': round(records[-1]['elapsed'] - records[0]['elapsed'], 2),
            'warmup_duration_sec': self.warmup,
            'total_robot_collisions': self.collision_tracker.total_robot_collisions,
            'total_wall_collisions': self.collision_tracker.total_wall_collisions,
            'min_distance_overall': round(min_dist_overall, 4),
            'time_in_danger_percent': round((danger_count / n) * 100.0, 2),
            'mean_polarization': mean_pol,
            'std_polarization': std('polarization', mean_pol),
            'mean_milling_order': mean_mill,
            'std_milling_order': std('milling_order', mean_mill),
            'mean_nearest_neighbour_distance': mean_nnd,
            'std_nearest_neighbour_distance': std('mean_nnd', mean_nnd),
            'mean_control_effort': mean_effort,
            'mean_speed': mean_spd,
        }

    def _write_csv(self, filename: str):
        if not self.records:
            return
        keys = list(self.records[0].keys())
        with open(filename, 'w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=keys)
            writer.writeheader()
            writer.writerows(self.records)


def main(args=None):
    rclpy.init(args=args)
    recorder = MetricsRecorder()
    if recorder.supervisor is None:
        recorder.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return

    try:
        rclpy.spin(recorder)
    except (KeyboardInterrupt, SystemExit):
        if hasattr(recorder, 'is_finished') and not recorder.is_finished:
            recorder.finish_and_save()
    finally:
        recorder.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
