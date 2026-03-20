from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        Node(
            package='detect_pkg',
            executable='detect_node',
            name='detect_node',
            output='screen'
        ),

        Node(
            package='detect_pkg',
            executable='serial_bridge_node',
            name='serial_bridge_node',
            output='screen',
            parameters=[
                {"port": "/dev/ttyUSB0"}
            ]
        )

    ])
