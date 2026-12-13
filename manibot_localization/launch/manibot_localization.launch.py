import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    pkg_share_directory = get_package_share_directory("manibot_localization")

    ekf_param_file_path = os.path.join(pkg_share_directory, 'config', 'ekf.yaml')

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_param_file_path]
    )

    return LaunchDescription([
        ekf_node
    ])