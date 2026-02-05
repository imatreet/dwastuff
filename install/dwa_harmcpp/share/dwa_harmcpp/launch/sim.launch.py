from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, IncludeLaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import TimerAction


def generate_launch_description():

    pkg = get_package_share_directory('dwa_harm')

    # Paths
    world_file = os.path.join(pkg, 'world', 'empty.sdf')
    urdf_file  = os.path.join(pkg, 'urdf', 'car1.urdf')
    sdf_file  = os.path.join(pkg, 'world', 'car1.sdf')

    camera_cfg = os.path.join(pkg, 'config', 'camera_bridge.yaml')
    odom_cfg   = os.path.join(pkg, 'config', 'odom_bridge.yaml')
    cmdvel_cfg = os.path.join(pkg, 'config', 'cmdvel_bridge.yaml')

    return LaunchDescription([

        # Launch Gazebo Harmonic
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('ros_gz_sim'),
                    'launch',
                    'gz_sim.launch.py'
                )
            ),
            launch_arguments={'gz_args': world_file}.items()
        ),

        # Publish robot description
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': open(urdf_file).read()}],
            output='screen'
        ),
        # Spawn the robot

        Node(
                    package='ros_gz_sim',
                    executable='create',
                    arguments=[
                        '-name', 'car1',
                        '-file', sdf_file
                    ],
                    output='screen'
        ),
          

        # Camera bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='camera_bridge',
            parameters=[{'config_file': camera_cfg}],
            output='screen'
        ),

        # Odometry bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='odom_bridge',
            parameters=[{'config_file': odom_cfg}],
            output='screen'
        ),
    ])


