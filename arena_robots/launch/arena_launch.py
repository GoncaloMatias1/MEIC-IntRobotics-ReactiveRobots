import os

from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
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


def create_webots_controller(robot_name, urdf, ip_sub):
    controller = WebotsController(
        robot_name=robot_name,
        parameters=[{'robot_description': urdf}],
        respawn=True,
    )
    # By default in WSL, webots_ros2_driver parses /etc/resolv.conf and picks up
    # 10.255.255.254 (the WSL DNS proxy), which is NOT the Windows host.
    # We replace --ip-address with the user-configurable webots_ip (default 127.0.0.1).
    for item in controller.process_description.cmd:
        if isinstance(item, list) and any(getattr(s, 'text', str(s)).startswith('--ip-address=') for s in item):
            item.clear()
            item.extend([TextSubstitution(text='--ip-address='), ip_sub])
    return controller


CTRL_ARGS = {
    'turn_gain': '1.2',
    'max_angular': '0.8',
    'detect_range': '4.0',
    'min_dist': '0.30',
    'slow_dist': '1.20',
}

def generate_launch_description():
    pkg = get_package_share_directory('arena_robots')
    urdf = os.path.join(pkg, 'resource', 'two_wheeler.urdf')

    start_webots = LaunchConfiguration('start_webots')
    start_webots_arg = DeclareLaunchArgument(
        'start_webots',
        default_value='true',
        description='Whether to start the Webots simulator process (defaults to true; set false if Webots is already running)',
    )

    webots_ip = LaunchConfiguration('webots_ip')
    webots_ip_arg = DeclareLaunchArgument(
        'webots_ip',
        default_value='127.0.0.1',
        description='IP address of the Windows machine running Webots (default: 127.0.0.1)',
    )

    webots = WebotsLauncher(
        world=os.path.join(pkg, 'worlds', 'arena.wbt'),
        condition=IfCondition(start_webots),
    )
    
    ctrl_arg_decls = [DeclareLaunchArgument(k, default_value=v)
                      for k, v in CTRL_ARGS.items()]
    ctrl_params = {k: ParameterValue(LaunchConfiguration(k), value_type=float)
                   for k in CTRL_ARGS}

    nodes = []
    for i in range(1, N_ROBOTS + 1):
        name = f'robot_{i}'
        nodes.append(create_webots_controller(name, urdf, webots_ip))
        v, kappa = ROBOT_PARAMS[name]
        nodes.append(Node(
            package='arena_robots',
            executable='circle_commander',
            namespace=name,
            parameters=[{'linear': v, 'angular': v * kappa, **ctrl_params}],
        ))

    return LaunchDescription([
        start_webots_arg,
        *ctrl_arg_decls,
        webots_ip_arg,
        webots,
        *nodes,
        RegisterEventHandler(
            OnProcessExit(
                target_action=webots,
                on_exit=[EmitEvent(event=Shutdown())],
            ),
            condition=IfCondition(start_webots),
        ),
    ])
