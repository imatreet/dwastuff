import numpy as np
import array
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf_transformations import euler_from_quaternion
import time
import math
topic1='/odom'
topic2='/scan'
topic3='/mavros/setpoint_velocity/cmd_vel_unstamped'
class Apf(Node):
    def __init__(self,xdu,ydu,kau,kru,kthetau,gstaru,eps_orientu,eps_controlu):
        super().__init__("apf")
        self.xdp=xdu
        self.ydp=ydu
        self.kap=kau
        self.krp=kru
        self.kthetap=kthetau
        self.gstarp=gstaru
        self.eps_orient=eps_orientu
        self.eps_control=eps_controlu
        self.OdometryMsg=Odometry()
        self.LidarMsg=LaserScan()
        self.initialTime=time.time()
        self.msgOdometryTime=time.time()
        self.msgLidarTime=time.time()
        self.sitlvel=Twist()
        self.sitlvel.linear.x=0.0
        self.sitlvel.linear.y=0.0
        self.sitlvel.linear.z=0.0
        self.sitlvel.angular.x=0.0
        self.sitlvel.angular.y=0.0
        self.sitlvel.angular.z=0.0
        self.sitlpublisher = self.create_publisher(Twist,topic3,10)
        self.posesubscriber = self.create_subscription(Odometry,topic1,self.SensorCallbackPose,10)
        self.lidarsubscriber = self.create_subscription(LaserScan,topic2,self.SensorCallbackLidar,10)
        self.period = 0.05
        self.timer=self.create_timer(self.period,self.ControlFunction)
    def SensorCallbackPose(self, msg):
        self.OdometryMsg = msg
        self.msgOdometryTime = time.time()
    def SensorCallbackLidar(self, msg):
        self.LidarMsg = msg
        self.msgLidarTime = time.time()
    def orientationerror(self,theta,thetad):
        if (thetad>np.pi/2) and (thetad <= np.pi):
            if (theta>-3.14) and (theta<=-3.14/2):
                theta=theta+2*np.pi
        if (theta>np.pi/2) and (theta<=np.pi):
            if (thetad>-3.14) and (thetad<=-3.14/2):
                thetad=thetad+2*np.pi
        errorOrientation=thetad-theta
        return errorOrientation
    def ControlFunction(self):
        ka=self.kap
        kr=self.krp
        ktheta=self.kthetap
        gstar=self.gstarp
        xd=self.xdp
        yd=self.ydp
        x=self.OdometryMsg.pose.pose.position.x
        y=self.OdometryMsg.pose.pose.position.y
        quat=self.OdometryMsg.pose.pose.orientation
        quatl=[quat.x,quat.y,quat.z,quat.w]
        (roll,pitch,yaw)=euler_from_quaternion(quatl)
        theta=yaw
        LidarRanges=np.array(self.LidarMsg.ranges)
        angle_min=self.LidarMsg.angle_min
        angle_increment=self.LidarMsg.angle_increment                   
        vectorD=np.array([[x-xd],[y-yd]])
        gradUa=ka*vectorD
        AF=-gradUa
        indices_not_inf=np.where(~np.isinf(LidarRanges))[0]
        obstacleYES=len(indices_not_inf)>0
        if (obstacleYES):
            min_distances=[]
            min_distances_angles=[]
            nparts=24
            obstacles=np.array_split(LidarRanges,nparts)           
            for i in range(len(obstacles)):
                s=obstacles[i]
                min_index=np.argmin(s)
                min_distances.append(min(s))
                begining_index=15*i
                min_distances_angles.append(angle_min+angle_increment*(min_index*i))
            xo_min=[]
            yo_min=[]
            for i in range(len(min_distances)):
                xo_min.append(x+min_distances[i]*np.cos(min_distances_angles[i]+theta))
                yo_min.append(y+min_distances[i]*np.sin(min_distances_angles[i]+theta))
            g_values=[]
            gradUr=[]           
            for i in range(len(min_distances)):
                gradUr_i=np.array([[0],[0]])
                g_val=np.sqrt((x-xo_min[i])**2+(y-yo_min[i])**2)
                g_values.append(g_val)               
                if (g_val<=gstar):
                    pr=kr*((1/gstar)-(1/g_values[i]))*(1/((g_values[i])**3))
                    gradUr_i=pr*np.array([[x-xo_min[i]],[y-yo_min[i]]])
                gradUr.append(gradUr_i)
            RF=np.array([[0],[0]])
            for i in range(len(gradUr)):
                RF=RF+gradUr[i]
            RF=-RF
        if (obstacleYES):
            F=AF+RF
        else:
            F=AF
        thetad=math.atan2(F[1,0],F[0,0])
        eorient=self.orientationerror(theta,thetad)
        if (np.linalg.norm(vectorD,2)<self.eps_control):
            thetavel=0.0
            xvel=0.0
        else:
            if (eorient>np.abs(self.eps_orient)):
                thetavel=ktheta*eorient
                xvel=0.0
            else:
                thetavel=ktheta*eorient
                xvel=np.linalg.norm(F,2)
            if (np.abs(xvel)>2.5):
                xvel=2.4
            if thetavel > 1.0:
                thetavel=1.0
            if thetavel < -1.0:
                thetavel=-1.0
        if thetavel<=-0.01 or thetavel>=0.01 and xvel == 0:
                xvel = 0.03
        self.sitlvel.linear.x=0.0
        self.sitlvel.linear.y=xvel
        self.sitlvel.linear.z=0.0
        self.sitlvel.angular.x=0.0
        self.sitlvel.angular.y=0.0
        self.sitlvel.angular.z=thetavel
        print("vel of rover in sitl:",xvel,"thetavel of rover in sitl: ", thetavel)
        print("sending the control command")
        self.sitlpublisher.publish(self.sitlvel)            
        print("Received pose:")
        timediff=self.msgOdometryTime-self.initialTime
        print(f"time,x,y,theta:({timediff:.3f},{x:.3f},{y:.3f},{theta:.3f})")
def main(args=None):
    rclpy.init(args=args)
    xd_u=-30
    yd_u=30
    ka_u=20
    kr_u=4500
    ktheta_u=2
    gstar_u=8.0
    eps_orient_u=np.pi/10
    eps_control_u=2
    TestNode=Apf(xd_u,yd_u,ka_u,kr_u,ktheta_u,gstar_u,eps_orient_u,eps_control_u)
    rclpy.spin(TestNode)
    TestNode.destroy_node()
    rclpy.shutdown()
if __name__=='__main__':
    main()
