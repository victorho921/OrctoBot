import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
import xacro

def generate_launch_description():
    bringup_package = 'robot_bringup'
    driver_package = 'ros2_motor_driver'
    imu_package = 'mpu6050driver'
    rplidar_package = 'rplidar_ros'

    xacro_file = os.path.join(get_package_share_directory(bringup_package), 'description', 'urdf', 'urdf', 'core.urdf.xacro')
    hardware_config_file = os.path.join(get_package_share_directory(bringup_package), 'config', 'hardware_config.yaml')
    joy_params = os.path.join(get_package_share_directory(bringup_package),'config','joystick_params.yaml')
    ekf_params = os.path.join(get_package_share_directory(bringup_package),'config','ekf.yaml')
    twist_mux_params = os.path.join(get_package_share_directory(bringup_package),'config','twist_mux.yaml')


    robot_description_raw = Command([
        'xacro ', xacro_file, ' hardware_config_file:=', hardware_config_file
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_raw, value_type=str)
    }

    controller_config = os.path.join(get_package_share_directory(bringup_package), 'config', 'controller.yaml')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controller_config],
        output='screen'
    )

    joint_broadcaster_spawner = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'joint_state_broadcaster'],
        output='screen'
    )

    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller"],
        output="screen"
    )

    joy_node = Node(
            package='joy_linux',
            executable='joy_linux_node',
            parameters=[joy_params, 
            {
                'use_sim_time': False,
                'device_filename': '/dev/input/js0',
            }],
            output='screen'
         )

    teleop_node = Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_node',
            parameters=[joy_params, {'use_sim_time': False}],
            remappings=[('/cmd_vel','/cmd_vel_joy')]
         )

    twist_mux = Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            parameters=[twist_mux_params],
            remappings=[('/cmd_vel_out','/diff_drive_controller/cmd_vel_unstamped')]
         )

    imu = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(imu_package),'launch','mpu6050driver_launch.py'
                )]), launch_arguments={'use_sim_time': 'false'}.items()
    )

    rplidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory(rplidar_package), 'launch', 'rplidar_c1_launch.py'  
        )]),
        launch_arguments={
            'serial_port': '/dev/ttyUSB0',
            'frame_id': 'laser_frame',
            'angle_compensate': 'true',
            'scan_mode': 'Standard'
        }.items()
    )

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params,{'use_sim_time': False}],
    )


    return LaunchDescription([
        robot_state_publisher,
        controller_manager,
        joint_broadcaster_spawner,
        diff_drive_spawner,
        joy_node,
        teleop_node,
        twist_mux,
        imu,
        rplidar,
        ekf
    ])