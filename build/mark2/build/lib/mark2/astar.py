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
import xml.etree.ElementTree as ET
import matplotlib.pyplot as plt
import matplotlib.transforms as transforms
topic1='/mavros/setpoint_velocity/cmd_vel_unstamped'
topic2='/mavros/local_position/odom'
topic3='/scan'
class controller(Node):
    def __init__(self,path,xdu,ydu,kau,kru,kthetau,gstaru,eps_orientu,eps_controlu):
        super().__init__("controller")
        self.path=path
        self.current_goal_index = 0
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
        self.controlVel=Twist()
        self.controlVel.linear.x=0.0
        self.controlVel.linear.y=0.0
        self.controlVel.linear.z=0.0
        self.controlVel.angular.x=0.0
        self.controlVel.angular.y=0.0
        self.controlVel.angular.z=0.0
        self.controlpublisher = self.create_publisher(Twist,topic1,10)
        self.posesubscriber = self.create_subscription(Odometry,topic2,self.SensorCallbackPose,10)
        self.lidarsubscriber = self.create_subscription(LaserScan,topic3,self.SensorCallbackLidar,10)
        self.period = 0.05
        self.timer=self.create_timer(self.period,self.ControlFunction)
    def set_path(self, path):
        self.path = path
        self.current_goal_index = 0
        self.update_goal()
    def update_goal(self):
        if self.current_goal_index < len(self.path):
            self.xdp = self.path[self.current_goal_index].x
            self.ydp = self.path[self.current_goal_index].y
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
        vectorD=np.array([[x-xd],[y-yd]])
        if(xd-x)==0:
            if (yd-y)<0:
                thetad = -1.57
            if (yd-y)>0:
                thetad = 1.57
            if (yd-y)==0:
                thetad = 0
        else:
            thetad=math.atan2((yd-y),(xd-x))
        eorient=self.orientationerror(theta,thetad)
        if np.linalg.norm(vectorD, 2) < self.eps_control:
            self.current_goal_index += 1

            if self.current_goal_index >= len(self.path):
                # Final goal reached
                self.controlVel.linear.x = 0.0
                self.controlVel.angular.z = 0.0
                self.controlpublisher.publish(self.controlVel)
                self.get_logger().info("Final goal reached")
                return
            else:
                # Move to next subgoal
                self.update_goal()
                return

        else:
            if (eorient>np.abs(self.eps_orient)):
                thetavel=ktheta*eorient
                xvel=0.0
            else:
                thetavel=ktheta*eorient
                xvel=np.linalg.norm(vectorD,2)
            if (np.abs(xvel)>3.0):
                xvel=3.0
        self.controlVel.linear.x=xvel
        self.controlVel.linear.y=0.0
        self.controlVel.linear.z=0.0
        self.controlVel.angular.x=0.0
        self.controlVel.angular.y=0.0
        self.controlVel.angular.z=thetavel
        print("sending the control command")
        self.controlpublisher.publish(self.controlVel)
        print("Received pose:")
        timediff=self.msgOdometryTime-self.initialTime
        print(f"time,x,y,theta:({timediff:.3f},{x:.3f},{y:.3f},{theta:.3f})")
        print("velocity", xvel)
        print("error",np.linalg.norm(vectorD,2))
def load_obstacles_from_sdf(sdf_file):
    tree = ET.parse(sdf_file)
    root = tree.getroot()

    rects = []
    for link in root.iter("link"):
            pose=link.find("pose")
            size=link.find(".//box/size")
            if pose is None or size is None:
                continue
            x,y,z,roll,pitch,yaw=map(float,pose.text.split())
            l,w,h=map(float,size.text.split())

            rects.append((x,y,l,w,yaw))
    return rects 
obstacles1=[]
obstacles2 = load_obstacles_from_sdf("/home/aakriti/building_editor_models/maze3/model.sdf")
fig, ax = plt.subplots()
for x, y, r in obstacles1:
     circle = plt.Circle((x, y), r, color='black')
     ax.add_patch(circle)
for cx, cy, l, w, yaw in obstacles2:
    rect = plt.Rectangle(
        (-l/2, -w/2),   # rectangle in local frame
        l,
        w,
        facecolor='black',
        edgecolor='black')

    t = transforms.Affine2D() \
        .rotate(yaw) \
        .translate(cx, cy)

    rect.set_transform(t + ax.transData)
    ax.add_patch(rect)


sc = ax.scatter([], [], c='r', s=10)
ax.set_aspect('equal')
ax.set_xlim(-40, 40)
ax.set_ylim(-40, 40)
class Node1():
    def __init__(self,x,y,gcost,parent):
        self.x=x
        self.y=y
        self.g=gcost               
        x2=-35
        y2=19
        self.p=parent
        hcost=((x2-x)**2+(y2-y)**2)**(1/2)
        self.h=hcost
        self.f=self.g+self.h
OdometryMsg=Odometry()
x1=OdometryMsg.pose.pose.position.x
y1=OdometryMsg.pose.pose.position.y
start=Node1(-35,-33,0,None)
closedList=[]
openList=[start]
neighbours_list=[]
def node_exists(x, y, lst):
    for n in lst:
        if n.x == x and n.y == y:
            return True
    return False
def neighbours(p1):
    global neighbours_list
    neighbours_list.clear()
    x1, y1 = p1.x, p1.y    
    steps = [-3, 0, 3]

    for dx in steps:
        for dy in steps:
            nx, ny = x1 + dx, y1 + dy
            lis1=is_not_free(nx,ny)
            if dx == 0 and dy == 0:
                continue
            
            if [nx,ny] in lis1:
                continue
            neighbours_list.append([nx, ny])
def is_not_free(x,y):
    circlelist=[]
    for i in range(len(obstacles1)):
        list2=list(obstacles1[i])
        circlelist.append(list2)
    rectlist=[]
    for i in range(len(obstacles2)):
        list2=list(obstacles2[i])
        rectlist.append(list2)
    list1=[]
    for i in range(len(circlelist)):
        xc=circlelist[i][0]
        yc=circlelist[i][1]
        r=circlelist[i][2]
        if (x - xc)**2 + (y - yc)**2 <= r**2:
                list1.append([x,y])
    for i in range(len(rectlist)):
        xr=rectlist[i][0]
        yr=rectlist[i][1]
        l=rectlist[i][2] + 4
        b=rectlist[i][3] + 4
        yaw=rectlist[i][4]
        if int(yaw) == 0 or int(yaw) == 3:
            if xr-l/2<=x<=xr+l/2 and yr-b/2<=y<=yr+b/2:
                    list1.append([x,y])
        else:
             if xr-b/2<=x<=xr+b/2 and yr-l/2<=y<=yr+l/2:
                    list1.append([x,y])

    return list1
def parentnode(openlist,p1):
    if not openList:
       return
    pgcost=[]
    x=p1.x
    y=p1.y
    for i in range(len(openList)):
        p=openList[i]
        pcost=gcostf(x,y,p)
        pgcost.append(pcost)
    mincost=min(pgcost)
    indexp=pgcost.index(mincost)
    parent=openList[indexp]
    if mincost<gcostf(x,y,p1.p):
        p1.p=parent
        p1.g=mincost

pathlist=[]
def path(closedList):
    global pathlist
    current=closedList[len(closedList)-1]
    
    while current is not None:
        pathlist.append(current)
        print(current.x,current.y)
        print()
        current=current.p
    return pathlist
def gcostf(x1,y1,p):
    x2=p.x
    y2=p.y
    distance=((x2-x1)**2+(y2-y1)**2)**(1/2)
    gcost=p.g+distance
    return gcost
def astar():  
    global openList,closedList,p1
    openlistf=[]    
    for i in range(len(openList)):
        openlistf.append(openList[i].f)
    p1f= min(openlistf)
    index=openlistf.index(p1f)
    p1=openList[index]
    neighbours(p1)
    closedList.append(p1)
    openList.pop(index)    
    parentnode(openList,p1)
    neighboursx=[]
    for i in range(len(neighbours_list)):
        neighboursx.append(neighbours_list[i][0])
    neighboursy=[]
    for i in range(len(neighbours_list)):
        neighboursy.append(neighbours_list[i][1])
    for i in range(len(neighbours_list)):
        gcost=gcostf(neighboursx[i],neighboursy[i],p1)
        nodes=Node1(neighboursx[i],neighboursy[i],gcost,p1) 
        if not node_exists(neighboursx[i], neighboursy[i], openList) and not node_exists(neighboursx[i], neighboursy[i], closedList):
            openList.append(nodes)
while openList:
    astar()
    xp= [p.x for p in closedList]
    yp= [p.y for p in closedList]
    sc.set_offsets(np.c_[xp,yp])
    plt.pause(0.01)
    if p1.h<=1:        
        break

pathlist=path(closedList)
print("path found!")
pathlistreverse=pathlist[::-1]
pathlistreverse=pathlistreverse[::1]

def main(args=None):
    rclpy.init(args=args)
    path=pathlistreverse
    xdu=pathlistreverse[0].x
    ydu=pathlistreverse[0].y
    ka_u = 20
    kr_u = 600
    ktheta_u = 2
    gstar_u = 4.0
    eps_orient_u = np.pi / 10
    eps_control_u = 1.5

    TestNode = controller(path,
        pathlistreverse[0].x,
        pathlistreverse[0].y,
        ka_u, kr_u, ktheta_u,
        gstar_u, eps_orient_u, eps_control_u
    )
    rclpy.spin(TestNode)

    TestNode.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()


x=[p.x for p in pathlist]
y=[p.y for p in pathlist]
plt.scatter(x,y)
plt.plot(x, y, 'r-', linewidth=1)
plt.grid(True)
plt.show()