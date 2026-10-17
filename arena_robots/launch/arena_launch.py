import os
import random
from shutil import copyfileobj
import math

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


def get_robot_params(seed_val, n_robots=5):
    """Generate (linear_velocity, idle_angular_velocity) per robot.

    seed 0 (default): deterministic. Every robot circles the arena centre
    counter-clockwise, with its own speed and a slightly different curvature.
    seed != 0: randomised, reproducible for a given seed.
    """
    params = {}
    if seed_val == 0:
        for i in range(1, n_robots + 1):
            v = 0.5
            kappa = v / RING_RADIUS
            params[f'robot_{i}'] = (v, round(v * kappa, 4))
        return params

    rng = random.Random(seed_val)
    for i in range(1, n_robots + 1):
        v = round(rng.uniform(0.40, 0.60), 3)
        w = round(rng.uniform(-0.50, 0.50), 3)
        if abs(w) < 0.15:
            w = 0.25 if w >= 0 else -0.25
        params[f'robot_{i}'] = (v, w)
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
    with open(os.path.join(pkg, 'worlds', 'arena_empty.wbt'), 'r') as arena_emtpy, open(os.path.join(pkg, 'worlds', 'arena.wbt'), 'w') as arena:
        arena.truncate(0)
        copyfileobj(arena_emtpy, arena)
        arena.write('\n')
        delta = 2 * math.pi / n_robots
        colors = ['0.9 0.2 0.2', '0.2 0.8 0.2', '0.2 0.4 0.9', '0.9 0.8 0.1', '0.7 0.2 0.8']
        first_rotation = (math.pi + delta) / 2
        for i in range(0, n_robots):
            angle = i * delta
            rotation = first_rotation + angle
            arena.write(f'\nDEF ROBOT_{i + 1} TwoWheeler {{ name "robot_{i + 1}" translation {RING_RADIUS * math.cos(angle)} {RING_RADIUS * math.sin(angle)} 0.05 rotation 0 0 1 {rotation} color {colors[i % 5]} }}')

    
    webots = WebotsLauncher(
        world=os.path.join(pkg, 'worlds', 'arena.wbt'),
        condition=IfCondition(start_webots),
    )

    ctrl_params = {
        'min_dist': ParameterValue(LaunchConfiguration('stop_dist'), value_type=float),
        'detect_range': ParameterValue(LaunchConfiguration('detect_range'), value_type=float),
        'max_angular': ParameterValue(LaunchConfiguration('max_w'), value_type=float),
        'follow_gain': ParameterValue(LaunchConfiguration('follow_gain'), value_type=float),
        'avoid': ParameterValue(LaunchConfiguration('avoid'), value_type=float),
    }

    robot_params = get_robot_params(seed_val, n_robots)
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

    if record_metrics:
        experiment_name = f'lidar_seed_{seed_val}'
        nodes.append(Node(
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
            }],
        ))

    return [
        webots,
        *nodes,
        RegisterEventHandler(
            OnProcessExit(
                target_action=webots,
                on_exit=[EmitEvent(event=Shutdown())],
            ),
            condition=IfCondition(start_webots),
        ),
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
        description='Whether to automatically shutdown simulation after metrics recording (default: false)',
    )
    n_robots_arg = DeclareLaunchArgument(
        'n_robots',
        default_value='5',
        description='Number of robots (default: 5)',
    )
    ctrl_arg_decls = [
        DeclareLaunchArgument(k, default_value=v)
        for k, v in CTRL_ARGS.items()
    ]

    return LaunchDescription([
        start_webots_arg,
        webots_ip_arg,
        seed_arg,
        record_metrics_arg,
        duration_arg,
        warmup_arg,
        results_dir_arg,
        auto_shutdown_arg,
        n_robots_arg,
        *ctrl_arg_decls,
        OpaqueFunction(function=launch_setup),
    ])
