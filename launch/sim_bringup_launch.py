from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    sim_control_node = Node(
        package='openarm_control',
        executable='sim_control',
        name='sim_control_node',
    )

    return LaunchDescription([
        sim_control_node
    ])
