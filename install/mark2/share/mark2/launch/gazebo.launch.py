from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Package share directory
    pkg_path = get_package_share_directory('mark2')

    # URDF file (selected at launch)
    urdf_file = PathJoinSubstitution([
        pkg_path,
        'urdf',
        LaunchConfiguration('model')
    ])

    return LaunchDescription([

        # Launch argument to choose URDF
        DeclareLaunchArgument(
            'model',
            default_value='car1.urdf',
            description='URDF file to load from urdf/ folder'
        ),

        # Start Gazebo
        ExecuteProcess(
            cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_factory.so'],
            output='screen'
        ),

        # Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': Command(['cat ', urdf_file])
            }]
        ),

        Node(
            package = 'joint_state_publisher', 
            executable= 'joint_state_publisher',
            output='screen'
        ),

        # Spawn robot into Gazebo
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'my_robot'
            ]
        ),
    ])

