from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    teleop_node = Node(
        package='turtlesim',
        executable='turtle_teleop_key',
        name='teleop',
        output='screen',
        emulate_tty=True,
        remappings=[
            ('/turtle1/cmd_vel', '/cmd_vel'),
        ]
    )

    return LaunchDescription([
        teleop_node
    ])
