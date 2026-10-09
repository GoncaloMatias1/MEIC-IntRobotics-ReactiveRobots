import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

N_ROBOTS = 5


def generate_launch_description():
    pkg = get_package_share_directory('arena_robots')
    urdf = os.path.join(pkg, 'resource', 'two_wheeler.urdf')

    webots = WebotsLauncher(world=os.path.join(pkg, 'worlds', 'arena.wbt'))

    nodes = []
    for i in range(1, N_ROBOTS + 1):
        name = f'robot_{i}'
        nodes.append(WebotsController(
            robot_name=name,
            parameters=[{'robot_description': urdf}],
            respawn=True,
        ))
        nodes.append(Node(
            package='arena_robots',
            executable='circle_commander',
            namespace=name,
            parameters=[{'linear': 0.3, 'angular': 0.5}],
        ))

    return LaunchDescription([
        webots,
        *nodes,
        RegisterEventHandler(OnProcessExit(
            target_action=webots,
            on_exit=[EmitEvent(event=Shutdown())],
        )),
    ])
