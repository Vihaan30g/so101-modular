"""Self-collision pairs and IK plugin comparison. See so101_tasks/src/robot_check.cpp."""
from launch import LaunchDescription
from launch_ros.actions import Node
from so101_moveit_config import moveit_parameters


def generate_launch_description():
    return LaunchDescription([Node(package="so101_tasks", executable="robot_check", output="screen", parameters=[moveit_parameters("mock")])])
