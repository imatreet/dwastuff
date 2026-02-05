from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='depth_points_bridge',
        output='screen',
        arguments=[
            '/world/runway/model/wildthumper_4wd/link/depth_camera_link/'
            'sensor/rs_front/points'
            '@sensor_msgs/msg/PointCloud2'
            '@gz.msgs.PointCloudPacked'
        ],
    )

    points_filter = Node(
        package='dwa_harmcpp',
        executable='points_filter_node',
        name='points_filter',
        output='screen',
    )

    dwa = Node(
        package='nineeleven',
        executable='dwa',
        name='dwa',
        output='screen',
        arguments=['--ros-args', '--log-level', 'INFO'],
    )

    return LaunchDescription([
        bridge,
        points_filter,
        dwa,
    ])

