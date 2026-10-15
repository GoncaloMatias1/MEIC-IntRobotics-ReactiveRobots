import os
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

N_ROBOTS = 5

# (v [m/s], curvatura [1/m]): curvatura > 0 vira à esquerda, < 0 à direita
ROBOT_PARAMS = {
    'robot_1': (0.50, 0.5),
    'robot_2': (0.45, 0.4),
    'robot_3': (0.55, -0.5),
    'robot_4': (0.40, 0.6),
    'robot_5': (0.50, -0.4),
}


def create_webots_controller(robot_name, urdf, ip_sub, seed_val=0):
    controller = WebotsController(
        robot_name=robot_name,
        parameters=[{'robot_description': urdf, 'seed': int(seed_val)}],
        respawn=True,
    )
    # Replace --ip-address with user-configurable webots_ip (default 127.0.0.1)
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
}


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('arena_robots')
    urdf = os.path.join(pkg, 'resource', 'sonar_two_wheeler.urdf')

    start_webots = LaunchConfiguration('start_webots')
    webots_ip = LaunchConfiguration('webots_ip')
    seed_str = context.launch_configurations.get('seed', '0')
    seed_val = (
        int(seed_str)
        if seed_str.isdigit() or (seed_str.startswith('-') and seed_str[1:].isdigit())
        else 0
    )

    base_world = os.path.join(pkg, 'worlds', 'arena_sonar.wbt')
    world_to_launch = base_world

    if seed_val != 0 and os.path.exists(base_world):
        with open(base_world, 'r', encoding='utf-8') as f:
            world_content = f.read()
        if 'randomSeed' in world_content:
            world_content = re.sub(
                r'randomSeed\s+\d+', f'randomSeed {seed_val}', world_content
            )
        else:
            world_content = world_content.replace(
                'basicTimeStep 16', f'basicTimeStep 16\n  randomSeed {seed_val}'
            )

        seeded_world = os.path.join(pkg, 'worlds', f'arena_sonar_seed_{seed_val}.wbt')
        with open(seeded_world, 'w', encoding='utf-8') as f:
            f.write(world_content)
        world_to_launch = seeded_world

    webots = WebotsLauncher(
        world=world_to_launch,
        condition=IfCondition(start_webots),
    )

    ctrl_params = {
        'linear': ParameterValue(LaunchConfiguration('v_nom'), value_type=float),
        'min_dist': ParameterValue(LaunchConfiguration('stop_dist'), value_type=float),
        'detect_range': ParameterValue(LaunchConfiguration('detect_range'), value_type=float),
        'max_angular': ParameterValue(LaunchConfiguration('max_w'), value_type=float),
    }

    nodes = []
    for i in range(1, N_ROBOTS + 1):
        name = f'robot_{i}'
        nodes.append(create_webots_controller(name, urdf, webots_ip, seed_val=seed_val))
        v, kappa = ROBOT_PARAMS[name]
        nodes.append(Node(
            package='arena_robots',
            executable='circle_commander',
            namespace=name,
            parameters=[{
                'linear': v,
                'angular': v * kappa,
                'sensor_type': 'sonar',
                **ctrl_params,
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
        description='Whether to start Webots simulator (set false if already running)',
    )
    webots_ip_arg = DeclareLaunchArgument(
        'webots_ip',
        default_value='127.0.0.1',
        description='IP address of the machine running Webots (default: 127.0.0.1)',
    )
    seed_arg = DeclareLaunchArgument(
        'seed',
        default_value='0',
        description='Random seed for simulation and drivers (default 0: unseeded)',
    )
    ctrl_arg_decls = [
        DeclareLaunchArgument(k, default_value=v)
        for k, v in CTRL_ARGS.items()
    ]

    return LaunchDescription([
        start_webots_arg,
        webots_ip_arg,
        seed_arg,
        *ctrl_arg_decls,
        OpaqueFunction(function=launch_setup),
    ])
