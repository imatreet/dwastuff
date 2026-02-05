import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from geometry_msgs.msg import TwistStamped
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import time
import math
topic1= '/cmd_vel'
topic2='/mavros/local_position/velocity_body'
class Controller(Node):
    def __init__(self):
        super().__init__("controller")
        self.controlVel=Twist()
        self.datamsg=TwistStamped()
        self.datamsgtime=time.time()
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.controlVel.linear.x=0.0
        self.controlVel.linear.y=0.0
        self.controlVel.linear.z=0.0
        self.controlVel.angular.x=0.0
        self.controlVel.angular.y=0.0
        self.controlVel.angular.z=0.0
        self.controlpublisher = self.create_publisher(Twist,topic1,10)
        self.sitlrovervel = self.create_subscription(TwistStamped, topic2, self.data,qos)
        self.period = 0.05
        self.timer=self.create_timer(self.period,self.ControlFunction)
    def data(self, msg):
        self.datamsg=msg
        self.datamsgtime=time.time()
    def ControlFunction(self):
        self.controlVel.linear.x=self.datamsg.twist.linear.x
        self.controlVel.linear.y=self.datamsg.twist.linear.y
        self.controlVel.linear.z=self.datamsg.twist.linear.z
        self.controlVel.angular.x=self.datamsg.twist.angular.x 
        self.controlVel.angular.y=self.datamsg.twist.angular.y
        self.controlVel.angular.z=self.datamsg.twist.angular.z        
        print("sending the control command")
        print(self.datamsg.twist)
        self.controlpublisher.publish(self.controlVel)
def main(args=None):
    rclpy.init(args=args)
    TestNode=Controller()
    rclpy.spin(TestNode)
    TestNode.destroy_node()
    rclpy.shutdown()
if __name__=='__main__':
    main()

        


