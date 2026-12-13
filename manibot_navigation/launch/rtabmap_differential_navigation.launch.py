import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_manibot_nav = get_package_share_directory('manibot_navigation')
    nav2_params = os.path.join(pkg_manibot_nav, 'config', 'differential', 'nav2_params_diff_rtabmap.yaml')

    # Nav2 Lifecycle Manager (brings up nav2 nodes managed by planner/controller servers)
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': [
                'behavior_server',
                'bt_navigator',
                'controller_server',
                'planner_server',
                # costmaps are managed internally by planner/controller servers
            ]
        }]
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        parameters=[nav2_params, {'use_sim_time': False}]
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        parameters=[nav2_params, {'use_sim_time': False}]
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        parameters=[nav2_params, {'use_sim_time': False}]
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        parameters=[nav2_params, {'use_sim_time': False}]
    )

    return LaunchDescription([
        planner_server,
        controller_server,
        bt_navigator,
        behavior_server,
        lifecycle_manager,
    ])
