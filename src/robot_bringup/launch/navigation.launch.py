import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription,RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from launch.event_handlers import OnProcessExit

def generate_launch_description():

    nav2_package = get_package_share_directory('nav2_bringup')

    nav2_params = os.path.join(get_package_share_directory('robot_bringup'), 'config', 'nav2_params.yaml')
    mapper_params_file = os.path.join(get_package_share_directory('robot_bringup'),'config','default_mapper_params_online_async.yaml')

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'),'launch','navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            # 'map': map_yaml_file,
            'params_file': nav2_params,
            'autostart': 'true'
        }.items()
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(get_package_share_directory('slam_toolbox'),'launch','online_async_launch.py')]), 
                launch_arguments={
                    'use_sim_time': 'false', 
                    'slam_params_file': mapper_params_file
                }.items()
    )
    # delayed_slam_toolbox = RegisterEventHandler(
    #     event_handler=OnProcessExit(
    #         target_action=nav2_launch,
    #         on_exit=[slam_toolbox],
    #     )
    # )


    return LaunchDescription([
        nav2_launch,
        # slam_toolbox
    ])
