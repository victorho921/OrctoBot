from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

import os


def generate_launch_description():

    ld = LaunchDescription()
    share_dir = get_package_share_directory("ros2_motor_driver")

    motordriver_node = Node(
        package='ros2_motor_driver',
        executable='',
        output='screen'
    )

    ld.add_action(motordriver_node)

    return ld