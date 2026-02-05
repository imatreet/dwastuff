import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Float32MultiArray


class DepthReader(Node):
    def __init__(self):
        super().__init__('depth_reader')
        self.depth = None
        self.h=360
        self.w=640
        self.h=int(0.5*self.h)
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            depth=10
        )
        self.sub = self.create_subscription(
            Image,
            '/world/runway/model/wildthumper/link/camera/sensor/rs_front/depth_image',
            self.cb,
            qos
        )
        self.msg1 = Float32MultiArray()
        self.msg1.data = []
        self.msg2 = Float32MultiArray()
        self.msg2.data = []
        self.pub1 = self.create_publisher(Float32MultiArray, 'minimum_distance', 10)
        self.create_timer(0.01, self.publish)
    def cb(self, msg):
        self.depth = np.frombuffer(msg.data, dtype=np.float32)
        self.depth = self.depth.reshape(msg.height, msg.width)
        self.get_logger().info("Depth frame received")
    def publish(self):           
        if self.depth is None:
            return  
        i = 0
        self.msg1.data = []
        self.msg2.data = []
        while i < self.w:
            j = 0
            list1=[]
            while j < self.h:
                if self.depth[j,i] == float('-inf'):
                    list1.append(float('inf'))
                else:
                    list1.append(self.depth[j,i])
                j=j+1
            min1= min(list1)
            self.msg1.data.append(min1)            
            i=i+1
        self.pub1.publish(self.msg1)       
def main():
    rclpy.init()
    node = DepthReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
if __name__=='__main__':
    main()
