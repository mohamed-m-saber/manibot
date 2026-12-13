import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    rviz_config_file = os.path.join(get_package_share_directory('manibot_visualization'), 'rviz', 'rtabmap.rviz')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]
    )

    teleop_node = Node(
        package='manibot_drivers',
        executable='teleop_node.py',
        name='teleop_node',
        output='screen',
        prefix='xterm -e'
    )

    return LaunchDescription([
        rviz_node,
        teleop_node
    ])
