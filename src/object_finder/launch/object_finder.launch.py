"""Find objects with the Gemini 335 and place them on the map.

Start the camera with depth_registration:=true first, then:

    ros2 launch object_finder object_finder.launch.py
    ros2 launch object_finder object_finder.launch.py model:=coco targets:="chair,bottle"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        ('model', 'shoe', str, 'shoe, or coco for 80 everyday objects'),
        ('targets', '', str, 'Comma separated names to look for; empty means all'),
        ('map_frame', 'map', str, 'Frame to place objects in; use odom without a map'),
        ('rate', '1.0', float, 'Most detections per second'),
        ('score_threshold', '0.0', float, 'Lowest score that counts; 0 uses the model default'),
        ('input_size', '320', int, 'Model image size; 416 sees smaller objects, half as fast'),
        ('threads', '2', int, 'CPU threads for detection (the Pi 4 has 4 cores)'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=text)
         for name, default, _, text in arguments]
        + [Node(
            package='object_finder',
            executable='object_finder',
            name='object_finder',
            output='screen',
            parameters=[{
                name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                for name, _, kind, _ in arguments
            }],
        )])
