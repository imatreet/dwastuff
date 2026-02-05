import rclpy
from rclpy.node import Node
import math
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py import point_cloud2
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import (QoSProfile,ReliabilityPolicy,HistoryPolicy,DurabilityPolicy,)



class DepthToLaserScan(Node):

    def __init__(self):
        super().__init__('depth_to_laserscan')

        self.hfov = 1.5184
        self.ANGLE_MIN = -self.hfov / 2.0
        self.ANGLE_MAX =  self.hfov / 2.0

        self.numangles = 180
        self.RANGE_MIN = 0.2
        self.RANGE_MAX = 6.0
        sensor_qos = QoSProfile(
          reliability=ReliabilityPolicy.BEST_EFFORT,
           history=HistoryPolicy.KEEP_LAST,
           depth=5,
           durability=DurabilityPolicy.VOLATILE
        )


        self.sub = self.create_subscription(PointCloud2,'Filtered_points',self.cloud_callback,sensor_qos)

        self.pub = self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)

        self.get_logger().info("Depth to LaserScan node started")

    def cloud_callback(self, msg: PointCloud2):

        angle_increment = (self.ANGLE_MAX - self.ANGLE_MIN) / self.numangles
        ranges = [float('inf')] * self.numangles

        first_x = None
        first_y = None
        first_theta = None

        for x_cam, y_cam, z_cam in point_cloud2.read_points(
                msg, field_names=("x", "y", "z"), skip_nans=True):

            x_base = x_cam
            y_base = y_cam

            if x_base <= 0.0:
                continue

            r = math.sqrt(x_base * x_base + y_base * y_base)

            if r < self.RANGE_MIN or r > self.RANGE_MAX:
                continue

            theta = math.atan2(y_base, x_base)

            if theta < self.ANGLE_MIN or theta > self.ANGLE_MAX:
                continue

            angleno = int((theta - self.ANGLE_MIN) / angle_increment)

            if 0 <= angleno < self.numangles:
                ranges[angleno] = min(ranges[angleno], r)

                if first_x is None:
                    first_x = x_base
                    first_y = y_base
                    first_theta = theta

        ranges = [
            r if math.isfinite(r) else float('inf')
            for r in ranges
        ]

        finite_count = sum(math.isfinite(r) for r in ranges)
        
        self.get_logger().info(
            f"Scan stats to min={min(ranges):.2f}, finite={finite_count}/{len(ranges)}"
        )

        if first_x is not None:
            self.get_logger().warn(
                f"x_base={first_x:.2f}, y_base={first_y:.2f}, "
                f"theta={first_theta * 180 / math.pi:.1f}deg"
            )

        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = "base_link"

        scan.angle_min = self.ANGLE_MIN
        scan.angle_max = self.ANGLE_MAX
        scan.angle_increment = angle_increment
        scan.range_min = self.RANGE_MIN
        scan.range_max = self.RANGE_MAX
        scan.ranges = ranges

        self.pub.publish(scan)


def main():
    rclpy.init()
    node = DepthToLaserScan()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
