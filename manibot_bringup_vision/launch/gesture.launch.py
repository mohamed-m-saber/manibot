from launch import LaunchDescription
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(
            cmd=['python3', 'app.py'],
            cwd='/home/manibot/manibot_ws/install/manibot_vision/lib/manibot_vision/hand_gesture',
            output='screen',
            name='hand_gesture_node'
        )
    ])
