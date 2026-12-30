"""Test launch for the Orbbec Gemini 335.

Starts only the camera driver, with light settings for a Raspberry Pi 4.

    ros2 launch robot_bringup camera.launch.py
    ros2 launch robot_bringup camera.launch.py enable_point_cloud:=true
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    camera_package = 'orbbec_camera'

    # The width, height and fps must be a mode the camera supports,
    # otherwise the driver refuses to start the stream.
    declared_arguments = [
        DeclareLaunchArgument('width', default_value='640',
                              description='Color and depth image width'),
        DeclareLaunchArgument('height', default_value='480',
                              description='Color and depth image height'),
        DeclareLaunchArgument('fps', default_value='15',
                              description='Color and depth frame rate'),
        DeclareLaunchArgument('enable_point_cloud', default_value='false',
                              description='Publish /camera/depth/points (heavy on the Pi)'),
        DeclareLaunchArgument('depth_registration', default_value='false',
                              description='Align depth to the color image (uses more CPU)'),
    ]

    width = LaunchConfiguration('width')
    height = LaunchConfiguration('height')
    fps = LaunchConfiguration('fps')

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory(camera_package), 'launch', 'gemini_330_series.launch.py'
        )]),
        launch_arguments={
            'camera_name': 'camera',

            'enable_color': 'true',
            'color_width': width,
            'color_height': height,
            'color_fps': fps,
            'color_format': 'MJPG',     # compressed on the USB link

            'enable_depth': 'true',
            'depth_width': width,
            'depth_height': height,
            'depth_fps': fps,
            'depth_format': 'Y16',

            # Not needed for the test
            'enable_left_ir': 'false',
            'enable_right_ir': 'false',

            'enable_point_cloud': LaunchConfiguration('enable_point_cloud'),
            'depth_registration': LaunchConfiguration('depth_registration'),
        }.items()
    )

    return LaunchDescription(declared_arguments + [camera])