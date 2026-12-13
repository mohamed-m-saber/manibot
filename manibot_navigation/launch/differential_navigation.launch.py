import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():
    # Declare 'use_sim_time' argument

    pkg_my_robot_navigation = get_package_share_directory('manibot_navigation')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    # Map to navigate on: `map:=/full/path/name.yaml` (robot.sh passes the
    # current map). Default stays BUE.yaml as before.
    map_arg = DeclareLaunchArgument(
        'map', default_value=os.path.join(pkg_my_robot_navigation, 'maps', 'BUE.yaml'),
        description='Full path to the map yaml')
    map_file_path = LaunchConfiguration('map')

    # Path to Nav2 parameters file
    nav2_params_file = os.path.join(pkg_my_robot_navigation, 'config','differential','nav2_params_diff.yaml')

    # Nav2 Bringup launch (AMCL, Map Server, etc.)
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_file_path,
            'params_file': nav2_params_file,
            'autostart': 'true',
        }.items(),
    )

    return LaunchDescription(
        [
        map_arg,
        nav2_bringup_launch
        ]
    )
