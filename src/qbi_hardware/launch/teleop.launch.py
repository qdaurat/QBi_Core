from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. The Bluetooth Controller Node
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node'
        ),
        # 2. Your Walking Math Node
        Node(
            package='qbi_hardware',
            executable='walking_node',
            name='walking_node'
        ),
        # 3. Your Serial Hardware Node
        Node(
            package='qbi_hardware',
            executable='hardware_node',
            name='hardware_node'
        )
    ])