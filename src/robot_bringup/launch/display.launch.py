import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    bringup_package = 'robot_bringup'
    xacro_file = os.path.join(get_package_share_directory(bringup_package), 'description', 'urdf', 'urdf', 'core.urdf.xacro')
    hardware_config_file = os.path.join(get_package_share_directory(bringup_package), 'config', 'hardware_config.yaml')

    robot_description_raw = Command([
        'xacro ', xacro_file, ' hardware_config_file:=', hardware_config_file
    ])
    
    robot_description = {
        'robot_description': ParameterValue(robot_description_raw, value_type=str)
    }

    # 4. Configure the Robot State Publisher node
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    # 5. Configure the Joint State Publisher GUI node (creates sliders for moving joints)
    joint_state_publisher = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )

    # 6. Configure RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        # Optional: Add arguments=['-d', path_to_rviz_config] if you save your layout later
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher,
        rviz_node
    ])