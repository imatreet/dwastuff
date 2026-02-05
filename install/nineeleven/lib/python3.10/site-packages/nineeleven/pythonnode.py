import rclpy
from rclpy.node import Node

import open3d as o3d
import numpy as np

from sensor_msgs.msg import PointCloud2
from nineeleven.open3d_conversions import (ros2_to_open3d,
open3d_to_ros2,
)


class CloudProcess(Node):

    def __init__(self):
        super().__init__('cloudy_boy')

        self.sub = self.create_subscription(PointCloud2,'/camera/points', self.cloud_callback,10)
        self.pub = self.create_publisher(PointCloud2,'/Filtered_points',10)
        self.get_logger().info("Cloudy_boy started(filter nahi)")

    def cloud_callback(self, msg: PointCloud2):
        
        o3d_cloud = ros2_to_open3d(msg)
        if len(o3d_cloud.points) < 10:
             return
        o3d_cloud = self.crop_yz_with_bbox( o3d_cloud, y_min=-0.25, y_max=0.70, z_min=0.35, z_max=6.0 ) 
        if len(o3d_cloud.points) == 0:
             return
        ros_cloud = open3d_to_ros2( o3d_cloud, frame_id=msg.header.frame_id )
        self.pub.publish(ros_cloud)

        self.get_logger().info( f"Filtered points: {len(o3d_cloud.points)}" ) 

    def crop_yz_with_bbox(self, o3d_cloud, y_min, y_max, z_min, z_max): 
            BIG = 20.0
            bbox = o3d.geometry.AxisAlignedBoundingBox( min_bound=np.array([-BIG, y_min, z_min]), max_bound=np.array([ BIG, y_max, z_max]) ) 
            return o3d_cloud.crop(bbox)


def main():
    rclpy.init()
    node = CloudProcess()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()


