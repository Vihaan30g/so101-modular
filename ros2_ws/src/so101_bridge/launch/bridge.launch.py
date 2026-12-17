"""Launch the ROS side of the bridge, optionally the hardware server too.

  ros2 launch so101_bridge bridge.launch.py                          # node only (server started by hand)
  ros2 launch so101_bridge bridge.launch.py simulate:=true start_server:=true \
       server_python:=/usr/bin/python3                                # full stack, no hardware
  ros2 launch so101_bridge bridge.launch.py start_server:=true \
       server_python:=$HOME/miniforge3/envs/lerobot/bin/python        # real arm
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _server(context):
    if LaunchConfiguration('start_server').perform(context).lower() != 'true':
        return []
    pkg = get_package_share_directory('so101_bridge')
    lib = os.path.join(os.path.dirname(os.path.dirname(pkg)), 'lib', 'so101_bridge')
    cmd = [
        # The LeRobot python must not see ROS' PYTHONPATH / LD_LIBRARY_PATH.
        'env', '-u', 'PYTHONPATH', '-u', 'LD_LIBRARY_PATH',
        LaunchConfiguration('server_python').perform(context), '-I',
        os.path.join(lib, 'so101_server.py'),
        '--config', LaunchConfiguration('server_config').perform(context),
    ]
    if LaunchConfiguration('simulate').perform(context).lower() == 'true':
        cmd.append('--simulate')
    # SIGINT first so the server can close its sockets and release the serial port.
    return [ExecuteProcess(cmd=cmd, output='screen', name='so101_server',
                           sigterm_timeout='8', sigkill_timeout='12')]


def generate_launch_description():
    share = get_package_share_directory('so101_bridge')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'bridge_node.yaml')),
        DeclareLaunchArgument('start_server', default_value='false'),
        DeclareLaunchArgument('simulate', default_value='false'),
        DeclareLaunchArgument('server_python', default_value='python3'),
        DeclareLaunchArgument('server_config', default_value=os.path.join(share, 'config', 'server.yaml')),
        OpaqueFunction(function=_server),
        Node(package='so101_bridge', executable='bridge_node', name='so101_bridge',
             parameters=[LaunchConfiguration('params')], output='screen'),
    ])
