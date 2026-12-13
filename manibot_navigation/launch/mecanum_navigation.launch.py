import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():
    # Declare 'use_sim_time' argument
    use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false'
    )

    pkg_my_robot_navigation = get_package_share_directory('manibot_navigation')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    map_file_path = os.path.join(pkg_my_robot_navigation, 'maps', 'room_1.yaml')

    # Path to Nav2 parameters file
    nav2_params_file = os.path.join(pkg_my_robot_navigation, 'config','mecanum','nav2_params_mec.yaml')

    # Nav2 Bringup launch (AMCL, Map Server, etc.)
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_file_path,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': nav2_params_file,
            'autostart': 'true',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
            description='Flag to enable use_sim_time'
        ),
        nav2_bringup_launch,

    ])
