from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_path = get_package_share_directory('my_robot_1')
    model_arg = DeclareLaunchArgument(
        'model',
        default_value='car.urdf',
        description='URDF file name'
    )
    urdf_file = PathJoinSubstitution([
        pkg_path,
        'urdf',
        LaunchConfiguration('model')
    ])


    return LaunchDescription([

        model_arg,

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            arguments=[urdf_file],
            output='screen'
        ),
        
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen'
        ),

        Node(
            package='rviz2',
            executable='rviz2'
        )

    ])
