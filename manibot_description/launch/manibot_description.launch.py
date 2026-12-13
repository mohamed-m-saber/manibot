import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_project_description = get_package_share_directory('manibot_description')
    
    urdf = os.path.join(pkg_project_description, 'urdf', 'manibot.urdf')
    
    # Read the URDF content directly from the file
    with open(urdf, 'r') as infp:
        robot_description_content = infp.read()
    
    robot_description = {'robot_description': robot_description_content}
    
    # Publishes TF for links of the robot without joints
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description] 
    )
    
    # Publishes TF for links of the robot without joints
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='both',
        parameters=[{ 'use_sim_time' : False }]
    )
    
    return LaunchDescription([
    robot_state_publisher,
    joint_state_publisher
    ])
