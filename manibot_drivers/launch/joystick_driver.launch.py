from launch_ros.actions import Node
from launch import LaunchDescription


def generate_launch_description():

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen'
    )

    joystick_node = Node(
        package='manibot_drivers',
        executable='joystick_node.py',
        name='joystick_node',
        output='screen'
    )

    return LaunchDescription([
        joy_node,
        joystick_node,
    ])
    
    
    
