import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher

N_ROBOTS = 5
WEBOTS_IP = '127.0.0.1'
PORT = '1234'


def generate_launch_description():
    pkg = get_package_share_directory('arena_robots')
    urdf = os.path.join(pkg, 'resource', 'two_wheeler.urdf')
    controller = os.path.join(
        get_package_share_directory('webots_ros2_driver'),
        'scripts', 'webots-controller')

    webots = WebotsLauncher(world=os.path.join(pkg, 'worlds', 'arena.wbt'))

    nodes = []
    for i in range(1, N_ROBOTS + 1):
        name = f'robot_{i}'
        nodes.append(ExecuteProcess(
            cmd=[controller, f'--robot-name={name}', '--protocol=tcp',
                 f'--ip-address={WEBOTS_IP}', f'--port={PORT}',
                 'ros2', '--ros-args', '-r', f'__ns:=/{name}',
                 '-p', f'robot_description:={urdf}'],
            additional_env={'WEBOTS_HOME': '/usr/local/webots'},
            output='screen',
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