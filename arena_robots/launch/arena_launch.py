import math
import os
import random
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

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
    """
    Generate (linear_velocity, idle_angular_velocity) per robot.

    If linear_range or linear is specified:
        Use the specified range or constant. If min == max, all robots receive that exact value.
        If min < max, each robot's speed is sampled uniformly from [min, max] using seed_val.
    Otherwise fallback to default:
        seed 0: v = 0.5, w = round(v * v / RING_RADIUS, 4)
        seed != 0: v in [0.40, 0.60], w in [-0.50, 0.50]
    """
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


def create_webots_controller(robot_name, urdf, ip_sub, linear=0.5, angular=0.25, seed_val=0):
    controller = WebotsController(
        robot_name=robot_name,
        parameters=[{
            'robot_description': urdf,
            'seed': int(seed_val),
            'linear': float(linear),
            'angular': float(angular),
        }],
        respawn=True,
    )
    # By default in WSL, webots_ros2_driver parses /etc/resolv.conf and picks up
    # 10.255.255.254 (the WSL DNS proxy), which is NOT the Windows host.
    # We replace --ip-address with the user-configurable webots_ip (default 127.0.0.1).
    for item in controller.process_description.cmd:
        if (
            isinstance(item, list)
            and any(getattr(s, 'text', str(s)).startswith('--ip-address=') for s in item)
        ):
            item.clear()
            item.extend([TextSubstitution(text='--ip-address='), ip_sub])
    return controller


CTRL_ARGS = {
    'v_nom': '0.75',
    'stop_dist': '1.0',
    'detect_range': '4.0',
    'max_w': '1.0',
    'follow_gain': '1.75',
    'avoid': '1.0',
}


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('arena_robots')
    urdf = os.path.join(pkg, 'resource', 'two_wheeler.urdf')

    start_webots = LaunchConfiguration('start_webots')
    webots_ip = LaunchConfiguration('webots_ip')
    seed_str = context.launch_configurations.get('seed', '0')
    seed_val = (
        int(seed_str)
        if seed_str.isdigit() or (seed_str.startswith('-') and seed_str[1:].isdigit())
        else 0
    )

    n_robots = int(context.launch_configurations.get('n_robots', '5'))
    sensor_noise_str = context.launch_configurations.get('sensor_noise', '0.0')
    try:
        sensor_noise_val = float(sensor_noise_str)
    except ValueError:
        sensor_noise_val = 0.0

    linear_str = context.launch_configurations.get('linear', '').strip()
    angular_str = context.launch_configurations.get('angular', '').strip()
    linear_range_str = context.launch_configurations.get('linear_range', '').strip()
    angular_range_str = context.launch_configurations.get('angular_range', '').strip()
    follow_intensity_str = context.launch_configurations.get('follow_intensity', '1.0').strip()
    follow_gain_str = context.launch_configurations.get('follow_gain', '1.75').strip()
    experiment_name_str = context.launch_configurations.get('experiment_name', '').strip()

    try:
        base_follow_gain = float(follow_gain_str)
    except ValueError:
        base_follow_gain = 1.75

    follow_intensity_clean = follow_intensity_str.rstrip('%').strip()
    try:
        intensity_val = float(follow_intensity_clean)
        if intensity_val > 1.0 and intensity_val <= 100.0:
            intensity_val /= 100.0
    except ValueError:
        intensity_val = 1.0

    effective_follow_gain = base_follow_gain * intensity_val

    empty_world = os.path.join(pkg, 'worlds', 'arena_empty.wbt')
    target_world = os.path.join(pkg, 'worlds', 'arena.wbt')

    with open(empty_world, 'r', encoding='utf-8') as arena_empty:
        world_content = arena_empty.read()

    if seed_val != 0:
        if 'randomSeed' in world_content:
            world_content = re.sub(
                r'randomSeed\s+\d+', f'randomSeed {seed_val}', world_content
            )
        else:
            world_content = world_content.replace(
                'basicTimeStep 16', f'basicTimeStep 16\n  randomSeed {seed_val}'
            )

    with open(target_world, 'w', encoding='utf-8') as arena:
        arena.write(world_content)
        arena.write('\n')
        delta = 2 * math.pi / n_robots
        colors = ['0.9 0.2 0.2', '0.2 0.8 0.2', '0.2 0.4 0.9', '0.9 0.8 0.1', '0.7 0.2 0.8']
        first_rotation = (math.pi + delta) / 2
        for i in range(0, n_robots):
            angle = i * delta
            rotation = first_rotation + angle
            x_pos = RING_RADIUS * math.cos(angle)
            y_pos = RING_RADIUS * math.sin(angle)
            noise_param = f' noise {sensor_noise_val}' if sensor_noise_val > 0.0 else ''
            arena.write(
                f'\nDEF ROBOT_{i + 1} TwoWheeler {{ '
                f'name "robot_{i + 1}" '
                f'translation {x_pos:.3f} {y_pos:.3f} 0.05 '
                f'rotation 0 0 1 {rotation:.4f} '
                f'color {colors[i % 5]}'
                f'{noise_param} }}'
            )

    webots = WebotsLauncher(
        world=os.path.join(pkg, 'worlds', 'arena.wbt'),
        condition=IfCondition(start_webots),
    )

    ctrl_params = {
        'min_dist': ParameterValue(LaunchConfiguration('stop_dist'), value_type=float),
        'detect_range': ParameterValue(LaunchConfiguration('detect_range'), value_type=float),
        'max_angular': ParameterValue(LaunchConfiguration('max_w'), value_type=float),
        'follow_gain': effective_follow_gain,
        'avoid': ParameterValue(LaunchConfiguration('avoid'), value_type=float),
    }

    robot_params = get_robot_params(
        seed_val=seed_val,
        n_robots=n_robots,
        linear=linear_str,
        angular=angular_str,
        linear_range=linear_range_str,
        angular_range=angular_range_str,
    )
    nodes = []
    for i in range(1, n_robots + 1):
        name = f'robot_{i}'
        v, w_idle = robot_params[name]
        nodes.append(create_webots_controller(
            name, urdf, webots_ip, linear=v, angular=w_idle, seed_val=seed_val
        ))
        nodes.append(Node(
            package='arena_robots',
            executable='circle_commander',
            namespace=name,
            parameters=[{
                'linear': v,
                'angular': w_idle,
                'seed': seed_val,
                'sensor_noise': sensor_noise_val,
                **ctrl_params,
            }],
        ))

    record_metrics = context.launch_configurations.get(
        'record_metrics', 'true'
    ).lower() in ('true', '1')
    duration = float(context.launch_configurations.get('duration', '60.0'))
    warmup = float(context.launch_configurations.get('warmup', '5.0'))
    results_dir = context.launch_configurations.get('results_dir', 'experiment_results')
    auto_shutdown = context.launch_configurations.get(
        'auto_shutdown', 'false'
    ).lower() in ('true', '1')

    linear_param_str = (
        linear_range_str if linear_range_str else (linear_str if linear_str else 'default')
    )
    angular_param_str = (
        angular_range_str if angular_range_str else (angular_str if angular_str else 'default')
    )

    if experiment_name_str:
        experiment_name = experiment_name_str
    else:
        noise_suffix = f'_noise_{sensor_noise_val}' if sensor_noise_val > 0.0 else ''
        experiment_name = f'lidar_n{n_robots}_seed_{seed_val}{noise_suffix}'

    recorder_node = None
    if record_metrics:
        recorder_node = Node(
            package='arena_robots',
            executable='metrics_recorder',
            parameters=[{
                'duration': duration,
                'warmup': warmup,
                'results_dir': results_dir,
                'experiment_name': experiment_name,
                'n_robots': n_robots,
                'webots_ip': webots_ip,
                'auto_shutdown': auto_shutdown,
                'sensor_noise': sensor_noise_val,
                'seed': seed_val,
                'follow_intensity': intensity_val,
                'linear_param': linear_param_str,
                'angular_param': angular_param_str,
            }],
        )
        nodes.append(recorder_node)

    event_handlers = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=webots,
                on_exit=[EmitEvent(event=Shutdown())],
            ),
            condition=IfCondition(start_webots),
        ),
    ]
    if auto_shutdown and recorder_node is not None:
        event_handlers.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=recorder_node,
                    on_exit=[EmitEvent(event=Shutdown())],
                ),
            )
        )

    return [
        webots,
        *nodes,
        *event_handlers,
    ]


def generate_launch_description():
    start_webots_arg = DeclareLaunchArgument(
        'start_webots',
        default_value='true',
        description='Whether to start Webots (defaults to true; set false if already running)',
    )
    webots_ip_arg = DeclareLaunchArgument(
        'webots_ip',
        default_value='127.0.0.1',
        description='IP address of the Windows machine running Webots (default: 127.0.0.1)',
    )
    seed_arg = DeclareLaunchArgument(
        'seed',
        default_value='0',
        description='Random seed for simulation and drivers (default 0: unseeded / time-based)',
    )
    sensor_noise_arg = DeclareLaunchArgument(
        'sensor_noise',
        default_value='0.0',
        description='Sensor noise standard deviation (default: 0.0 / none)',
    )
    record_metrics_arg = DeclareLaunchArgument(
        'record_metrics',
        default_value='true',
        description='Whether to automatically collect experiment metrics (default: true)',
    )
    duration_arg = DeclareLaunchArgument(
        'duration',
        default_value='60.0',
        description='Simulation experiment duration in seconds (0 for indefinite)',
    )
    warmup_arg = DeclareLaunchArgument(
        'warmup',
        default_value='5.0',
        description='Warmup time in seconds before recording post-transient metrics',
    )
    results_dir_arg = DeclareLaunchArgument(
        'results_dir',
        default_value='experiment_results',
        description='Directory to store metrics CSV and summary JSON',
    )
    auto_shutdown_arg = DeclareLaunchArgument(
        'auto_shutdown',
        default_value='false',
        description='Automatically shutdown simulation after metrics recording',
    )
    n_robots_arg = DeclareLaunchArgument(
        'n_robots',
        default_value='5',
        description='Number of robots (default: 5)',
    )
    experiment_name_arg = DeclareLaunchArgument(
        'experiment_name',
        default_value='',
        description='Custom experiment name for recorded files (empty for automatic)',
    )
    linear_arg = DeclareLaunchArgument(
        'linear',
        default_value='',
        description='Identical nominal linear speed in m/s for all robots (e.g. 0.5)',
    )
    angular_arg = DeclareLaunchArgument(
        'angular',
        default_value='',
        description='Identical nominal angular speed in rad/s for all robots (e.g. 1.0)',
    )
    linear_range_arg = DeclareLaunchArgument(
        'linear_range',
        default_value='',
        description=(
            'Range [min, max] to sample linear speed per robot based on seed (e.g. "[0.4, 0.6]")'
        ),
    )
    angular_range_arg = DeclareLaunchArgument(
        'angular_range',
        default_value='',
        description=(
            'Range [min, max] to sample angular speed per robot based on seed (e.g. "[0.8, 1.2]")'
        ),
    )
    follow_intensity_arg = DeclareLaunchArgument(
        'follow_intensity',
        default_value='1.0',
        description='Follow intensity factor (0.0 to 1.0 or percentage e.g. 0.75, 75%)',
    )
    ctrl_arg_decls = [
        DeclareLaunchArgument(k, default_value=v)
        for k, v in CTRL_ARGS.items()
    ]

    return LaunchDescription([
        start_webots_arg,
        webots_ip_arg,
        seed_arg,
        sensor_noise_arg,
        record_metrics_arg,
        duration_arg,
        warmup_arg,
        results_dir_arg,
        auto_shutdown_arg,
        n_robots_arg,
        experiment_name_arg,
        linear_arg,
        angular_arg,
        linear_range_arg,
        angular_range_arg,
        follow_intensity_arg,
        *ctrl_arg_decls,
        OpaqueFunction(function=launch_setup),
    ])
