import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from mavros_msgs.msg import OverrideRCIn, RCIn
from nav_msgs.msg import Odometry
from datetime import datetime


class RcIn(Node):
    def __init__(self):
        super().__init__('rcin_node')
        self.publisher=self.create_publisher(OverrideRCIn,'/mavros/rc/override',10)
        self.subscriber=self.create_subscription(Odometry,'/mavros/local_position/odom',self.odom_callback,QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, depth=10))
        self.start_time = datetime.now()
        self.timer = (self.create_timer(0.1, self.control_loop))

    def odom_callback(self,msg):
        self.currentposition= msg.pose.pose
        self.velocity= msg.twist.twist


    def control_loop(self):

        gone = (datetime.now() - self.start_time).total_seconds()
        potato=OverrideRCIn()
        potato.channels=[65535]*18
        if gone < 10:
            potato.channels[1]=1300
            self.get_logger().info('forward')
        elif gone < 20:
            potato.channels[1]=1800
            self.get_logger().info('backward')
        elif gone < 24.75:
            potato.channels[0]=1700
            potato.channels[1]=0
            self.get_logger().info('left')
        elif gone < 30:
            potato.channels[0]=0
            potato.channels[1]=1300
            self.get_logger().info('left forward')
        elif gone < 34.75:
            potato.channels[0]=1350
            potato.channels[1]=0
            self.get_logger().info('right')
        elif gone < 40:
            potato.channels[0]=0
            potato.channels[1]=1300
            self.get_logger().info('right forward')
        else:
            potato.channels[0]=0
            potato.channels[1]=0
            self.get_logger().info('stop')

        self.publisher.publish(potato)


def main(args=None):
    rclpy.init(args=args)
    node = RcIn()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()