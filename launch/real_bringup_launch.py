from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    ee_control_node = Node(
        package='openarm_control',
        executable='ee_control_node',
        name='ee_control_node',
    )

    return LaunchDescription([
        ee_control_node
    ])
