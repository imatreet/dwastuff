from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, IncludeLaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import TimerAction


def generate_launch_description():

    pkg = get_package_share_directory('mark2')

    # Paths
    world_file = os.path.join(pkg, 'worlds', 'wildthumper_runway.sdf')

    camera_cfg = os.path.join(pkg, 'config', 'camera_bridge.yaml')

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
            launch_arguments={'gz_args': f'-r {world_file}'}.items()
        ),
        # Camera bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='camera_bridge',
            parameters=[{'config_file': camera_cfg}],
            output='screen'
        ),
        # pythonnode
        Node(
            package='mark2',
            executable='pythonnode',
            name='pythonnode'
        ),
        # dwa_node
        Node(
            package = 'dwa_harmcpp',
            executable = 'points_filter_node',
            name = 'pfn'
        ),
    
    ])
