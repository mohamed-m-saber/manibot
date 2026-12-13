from launch_ros.actions import Node
from launch import LaunchDescription

def generate_launch_description():

    serial_arduino_node = Node(
        package='manibot_drivers',
        executable='serial_arduino_node.py',
        name='serial_arduino',
        output='screen',
        parameters=[
            {'serial_port': '/dev/ttyACM0'},
            {'baud_rate': 230400}
        ]
    )

    PID_node = Node(
        package='manibot_drivers',
        executable='PID_diff_node.py',
        name='PID',
        output='screen'
    )

    encoders_node = Node(
        package='manibot_drivers',
        executable='encoders_node.py',
        name='encoders',
        output='screen'
    )

    imu_node = Node(
        package='manibot_drivers',
        executable='imu_node.py',
        name='imu',
        output='screen'
    )

    shim_plugin_solve_node = Node(
        package='manibot_drivers',
        executable='shim_plugin_solve',
        name='shim_plugin_solve',
        output='screen'
    )

    return LaunchDescription([
        serial_arduino_node,
        PID_node,
        encoders_node,
        imu_node,
        shim_plugin_solve_node
    ])
