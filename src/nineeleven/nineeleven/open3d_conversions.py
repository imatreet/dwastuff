import numpy as np
import open3d as o3d
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def ros2_to_open3d(ros_cloud: PointCloud2) -> o3d.geometry.PointCloud:
    points = []

    for p in point_cloud2.read_points(
        ros_cloud,
        field_names=("x", "y", "z"),
        skip_nans=True
    ):
        points.append([p[0], p[1], p[2]])

    o3d_cloud = o3d.geometry.PointCloud()
    o3d_cloud.points = o3d.utility.Vector3dVector(np.array(points))
    return o3d_cloud


def open3d_to_ros2(
    o3d_cloud: o3d.geometry.PointCloud,
    frame_id: str
) -> PointCloud2:

    header = Header()
    header.stamp.sec = 0
    header.stamp.nanosec = 0
    header.frame_id = frame_id

    points = np.asarray(o3d_cloud.points)

    return point_cloud2.create_cloud_xyz32(header, points)
