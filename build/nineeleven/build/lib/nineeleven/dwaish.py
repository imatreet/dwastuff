'''import rclpy
import math
import time
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, Point
from sensor_msgs.msg import LaserScan
from math import cos, sin, atan2, pi, sqrt
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


class DwaPlanner(Node):
    def __init__(self):
        super().__init__('dwa')

        self.scan = None
        self.goal_x = 10.0
        self.goal_y = 10.0
        self.currentpose = None
        self.currentmotion = None
        self.max_linear_velocity = 1.0
        self.max_angular_velocity = 1.0
        self.max_linear_acc = 1.5
        self.max_angular_acc = 1.2
        self.robot_length = 0.4  
        self.robot_width = 0.2  
        self.goal_reached = False

        
        self.dt = 0.02
        self.play_time = 1.0


        self.subscription = self.create_subscription(LaserScan, '/scan', self.laser_scan_callback,qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, '/mavros/local_position/odom', self.odom_callback, qos_profile_sensor_data)
        self.control_timer = self.create_timer(0.02, self.control_loop)

        #self.alpha = -0.2    # heading weight
        self.beta = -6.0  # obstacle clearance weight  
        self.gamma = -0.04   # velocity weight
        self.lamda = -1.3    # distance to goal weight
        #self.delta = -0.16   # angular velocity weight
        self.cam_fov = math.radians(87)   
        self.cam_half_fov = self.cam_fov / 2.0
        self.prevobs=np.array
        self.t=0.01
        #self.history=[]


    def laser_scan_callback(self, msg):
        self.scan = msg

    def odom_callback(self, msg):
        self.currentpose = msg.pose.pose
        self.currentmotion = msg.twist.twist

    def control_loop(self):
        if self.goal_reached is True:
            return

        if self.scan is None or self.currentpose is None or self.currentmotion is None:
            self.get_logger().warn('Waiting for stuff...')
            return

        ox, oy = self.get_obstacle_points()

          #ox, oy = [], []
          #for t, obstacles in self.history[-50:]:
           #for x, y in obstacles:
            #ox.append(x)
            #oy.append(y)        
        #obstacles = list(zip(ox, oy))
        #entry = [0.02, obstacles]
        #self.history.append(entry)

        dist_to_goal = math.hypot(self.goal_x - self.currentpose.position.x, 
                                   self.goal_y - self.currentpose.position.y)
        
        self.get_logger().info(
            f"Robot: ({self.currentpose.position.x:.2f}, {self.currentpose.position.y:.2f}) "
            f"Goal: ({self.goal_x:.2f}, {self.goal_y:.2f}) Dist: {dist_to_goal:.2f}m")
        
        if dist_to_goal < 0.1:
            self.goal_reached = True
            cmdvel = Twist()
            cmdvel.linear.x = 0.0
            cmdvel.angular.z = 0.0
            self.cmd_pub.publish(cmdvel)
            self.control_timer.cancel
            self.get_logger().info('Goal reached!')
            return
        
        trajectories, velocities, angular_vels = self.velocity_analysis()
        
        best_v = 0.0
        best_w = 0.0
        best_score = float('inf')
        
        for trajectory, v, w in zip(trajectories, velocities, angular_vels):
            score = self.evaluate_score(trajectory, v, w, ox, oy)
            
            if score < best_score:
                best_score = score
                best_v = v
                best_w = w
        
        self.get_logger().info(f'Best: v={best_v:.3f}, w={best_w:.3f}, score={best_score:.3f}')
        
        cmdvel = Twist()
        cmdvel.linear.x = best_v
        cmdvel.angular.z = best_w
        self.cmd_pub.publish(cmdvel)

    def velocity_analysis(self):
        v_current = self.currentmotion.linear.x
        w_current = self.currentmotion.angular.z
        
        v_step = 0.05
        w_step = 0.005
        
        v_min = max(0.0, v_current - self.max_linear_acc * self.dt)
        v_max = min(self.max_linear_velocity, v_current + self.max_linear_acc * self.dt)
        #w_min = -self.max_angular_velocity #, w_current - self.max_angular_acc * self.dt)
        #w_max = self.max_angular_velocity #, w_current + self.max_angular_acc * self.dt)
        #v_min=0.0
        #v_max=self.max_linear_velocity
        w_min= max(-self.max_angular_velocity,w_current - self.max_angular_acc * self.dt)
        w_max=min(self.max_angular_velocity,w_current + self.max_angular_acc*self.dt)
        trajectories = []
        velocities = []
        angular_vels = []
        
        for v in np.arange(v_min, v_max + v_step, v_step):
            for w in np.arange(w_min, w_max + w_step, w_step):
                trajectory = self.predict_trajectory(v, w)
                trajectories.append(trajectory)
                velocities.append(v)
                angular_vels.append(w)
        
        return trajectories, velocities, angular_vels

    def predict_trajectory(self, v, w):
        current_state = np.array([
            self.currentpose.position.x, 
            self.currentpose.position.y,
            self.get_yaw(self.currentpose.orientation), v, w])
        trajectory = np.array(current_state)
        time = 0

        while time <= self.play_time:
            current_state[2] += w * self.dt  
            current_state[0] += v * math.cos(current_state[2]) * self.dt  
            current_state[1] += v * math.sin(current_state[2]) * self.dt  
            current_state[3] = v  
            current_state[4] = w 
            trajectory = np.vstack((trajectory, current_state))
            time += self.dt

        return trajectory

    def heading_score(self, trajectory):
        final_x = trajectory[-1, 0]
        final_y = trajectory[-1, 1]
        final_yaw = trajectory[-1, 2]
        
        angle_to_goal = math.atan2(self.goal_y - final_y, self.goal_x - final_x)
        
        error_angle = self.normalize_angle(angle_to_goal - final_yaw)
        
        score = (math.cos(error_angle) + 1.0)*100 / 2.0
        
        return score

    def velocity_score(self, v):
        #if self.max_linear_velocity == 0:
            #return 0.0
        return (v) / self.max_linear_velocity
    
    def omega_score(self, w):
        #if self.max_angular_velocity == 0:
            #return 0.0
        return abs(w) / self.max_angular_velocity

    def distance_to_goal_score(self, trajectory):
        final_x = trajectory[-1, 0] 
        final_y = trajectory[-1, 1] 
        
        dist = math.hypot(self.goal_x - final_x, self.goal_y - final_y) 
        
        return 1/(dist+1) 

    def obstacle_score(self, min_dist): 
        safe_zone = 0.35
        
        if min_dist >= safe_zone: 
            return min_dist / (min_dist + safe_zone) 

    def evaluate_score(self, trajectory, v, w, ox, oy):
        spinnono=0.0 
        if abs(v) < 0.5 and abs(w) > 0.3:
         spinnono = 1.0 


        final_x = trajectory[-1, 0] 
        final_y = trajectory[-1, 1] 
        start_x = trajectory[0, 0]
        start_y = trajectory[0, 1]
        angle = math.atan2(final_y - start_y, final_x - start_x)
        if angle > (self.cam_half_fov):
           return float('inf')
        min_dist = self.min_dist_points(ox, oy, trajectory)
        
        collision_threshold = 0.35
        if min_dist <collision_threshold:
            return float('inf')
        
        heading = self.heading_score(trajectory)
        velocity = self.velocity_score(v)
        distance = self.distance_to_goal_score(trajectory)
        #omega = self.omega_score(w)
        if len(ox) == 0:
            obstacle = 0.0
        else:
         obstacle = self.obstacle_score(min_dist)
        total = (self.beta * obstacle + 
                 self.gamma * velocity + 
                 self.lamda * distance + spinnono)  # (self.alpha * heading ++ self.delta * omega)
        
        return total

    def get_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return atan2(siny, cosy)

    def normalize_angle(self, angle):
        while angle > pi:
            angle -= 2 * pi
        while angle < -pi:
            angle += 2 * pi
        return angle

    def get_obstacle_points(self):
        ox, oy = [], []

        rx = self.currentpose.position.x
        ry = self.currentpose.position.y
        robot_yaw = self.get_yaw(self.currentpose.orientation)      
        angle = self.scan.angle_min

        for r in self.scan.ranges:
            if not math.isfinite(r) or r < 0.30 or r > 5.0:
                angle += self.scan.angle_increment
                continue

            lx = r * math.cos(angle)
            ly = r * math.sin(angle)
            
            gx = rx + lx * math.cos(robot_yaw) - ly * math.sin(robot_yaw)
            gy = ry + lx * math.sin(robot_yaw) + ly * math.cos(robot_yaw)

            ox.append(gx)
            oy.append(gy)

            angle += self.scan.angle_increment
        ox = ox[::]
        oy = oy[::]

        return ox, oy

    def min_dist_points(self, ox, oy, trajectory):
        if len(ox) == 0:
            return float('inf')
        
        ob = np.column_stack((ox, oy))
        path_xy = trajectory[:, 0:2]
        
        dx = path_xy[:, 0:1] - ob[:, 0]
        dy = path_xy[:, 1:2] - ob[:, 1]
        dist_matrix = np.hypot(dx, dy)
        
        min_dist = np.min(dist_matrix)

        return min_dist
    



def main(args=None):
    rclpy.init(args=args)
    
    dwa_planner = DwaPlanner()
    
    try:
        rclpy.spin(dwa_planner)
    except KeyboardInterrupt:
        pass
    finally:
        dwa_planner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


'''


import rclpy
import math
import time
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, Point
from sensor_msgs.msg import LaserScan
from math import cos, sin, atan2, pi, sqrt
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


class DwaPlanner(Node):
    def __init__(self):
        super().__init__('dwa')

        self.scan = None
        self.goal_x = 10.0
        self.goal_y = 10.0
        self.currentpose = None
        self.currentmotion = None
        self.max_linear_velocity = 0.5
        self.max_angular_velocity = 0.3
        self.max_linear_acc = 5.0
        self.max_angular_acc = 15.0
        self.robot_length = 0.4  
        self.robot_width = 0.2  
        self.goal_reached = False

        
        self.dt = 0.01
        self.play_time = 0.1


        self.subscription = self.create_subscription(LaserScan, '/scan', self.laser_scan_callback,qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, '/mavros/local_position/odom', self.odom_callback, qos_profile_sensor_data)
        self.control_timer = self.create_timer(0.01, self.control_loop)

        #self.alpha = -0.2    # heading weight
        self.beta = -3.1   # obstacle clearance weight  
        self.gamma = -0.01   # velocity weight
        self.lamda = -0.8    # distance to goal weight
        #self.delta = -0.16   # angular velocity weight
        self.cam_fov = math.radians(87)   
        self.cam_half_fov = self.cam_fov / 2.0
        self.prevobs=np.array
        self.t=0.01
        #self.history=[]


    def laser_scan_callback(self, msg):
        self.scan = msg

    def odom_callback(self, msg):
        self.currentpose = msg.pose.pose
        self.currentmotion = msg.twist.twist

    def control_loop(self):
        if self.goal_reached is True:
            return

        if self.scan is None or self.currentpose is None or self.currentmotion is None:
            self.get_logger().warn('Waiting for stuff...')
            return

        ox, oy = self.get_obstacle_points()

          #ox, oy = [], []
          #for t, obstacles in self.history[-50:]:
           #for x, y in obstacles:
            #ox.append(x)
            #oy.append(y)        
        #obstacles = list(zip(ox, oy))
        #entry = [0.02, obstacles]
        #self.history.append(entry)

        dist_to_goal = math.hypot(self.goal_x - self.currentpose.position.x, 
                                   self.goal_y - self.currentpose.position.y)
        
        self.get_logger().info(
            f"Robot: ({self.currentpose.position.x:.2f}, {self.currentpose.position.y:.2f}) "
            f"Goal: ({self.goal_x:.2f}, {self.goal_y:.2f}) Dist: {dist_to_goal:.2f}m")
                
        if dist_to_goal < 0.5:
            self.goal_reached = True
            cmdvel = Twist()
            cmdvel.linear.x = 0.0
            cmdvel.angular.z = 0.0
            self.cmd_pub.publish(cmdvel)
            self.control_timer.cancel
            self.get_logger().info('Goal reached!')
            return
        
        trajectories, velocities, angular_vels = self.velocity_analysis()
        
        best_v = 0.0
        best_w = 0.0
        best_score = float('inf')
        
        for trajectory, v, w in zip(trajectories, velocities, angular_vels):
            score = self.evaluate_score(trajectory, v, w, ox, oy)

            if score < best_score:
                best_score = score
                best_v = v
                best_w = w
                global waypoint
                waypoint=self.whereugo(trajectory)

        self.get_logger().info(f"CurrentGoal:({waypoint:.2f})m")


        
        self.get_logger().info(f'Best: v={best_v:.3f}, w={best_w:.3f}, score={best_score:.3f}')
        
        cmdvel = Twist()
        cmdvel.linear.x = best_v
        cmdvel.angular.z = best_w
        self.cmd_pub.publish(cmdvel)

    def velocity_analysis(self):
        v_current = self.currentmotion.linear.x
        w_current = self.currentmotion.angular.z
        
        v_step = 0.05
        w_step = 0.05
        
        v_min = max(0.0, v_current - self.max_linear_acc * self.dt)
        v_max = min(self.max_linear_velocity, v_current + self.max_linear_acc * self.dt)
        #w_min = -self.max_angular_velocity #, w_current - self.max_angular_acc * self.dt)
        #w_max = self.max_angular_velocity #, w_current + self.max_angular_acc * self.dt)
        #v_min=0.0
        #v_max=self.max_linear_velocity
        w_min= max(-self.max_angular_velocity,w_current - self.max_angular_acc * self.dt)
        w_max=min(self.max_angular_velocity,w_current + self.max_angular_acc*self.dt)
        trajectories = []
        velocities = []
        angular_vels = []
        
        for v in np.arange(v_min, v_max + v_step, v_step):
            for w in np.arange(w_min, w_max + w_step, w_step):
                trajectory = self.predict_trajectory(v, w)
                trajectories.append(trajectory)
                velocities.append(v)
                angular_vels.append(w)
        
        return trajectories, velocities, angular_vels

    def predict_trajectory(self, v, w):
        current_state = np.array([
            self.currentpose.position.x, 
            self.currentpose.position.y,
            self.get_yaw(self.currentpose.orientation), v, w])
        trajectory = np.array(current_state)
        time = 0

        while time <= self.play_time:
            current_state[2] += w * self.dt  
            current_state[0] += v * math.cos(current_state[2]) * self.dt  
            current_state[1] += v * math.sin(current_state[2]) * self.dt  
            current_state[3] = v  
            current_state[4] = w 
            trajectory = np.vstack((trajectory, current_state))
            time += self.dt

        return trajectory
    
    def whereugo(self,trajectory):
        finalx=trajectory[1,0]
        finaly=trajectory[1,1]
        return (finalx,finaly)

    def heading_score(self, trajectory):
        final_x = trajectory[-1, 0]
        final_y = trajectory[-1, 1]
        final_yaw = trajectory[-1, 2]
        
        angle_to_goal = math.atan2(self.goal_y - final_y, self.goal_x - final_x)
        
        error_angle = self.normalize_angle(angle_to_goal - final_yaw)
        
        score = (math.cos(error_angle) + 1.0)*100 / 2.0
        
        return score

    def velocity_score(self, v):
        #if self.max_linear_velocity == 0:
            #return 0.0
        return (v) / self.max_linear_velocity
    
    def omega_score(self, w):
        #if self.max_angular_velocity == 0:
            #return 0.0
        return abs(w) / self.max_angular_velocity

    def distance_to_goal_score(self, trajectory):
        final_x = trajectory[-1, 0] 
        final_y = trajectory[-1, 1] 
        
        dist = math.hypot(self.goal_x - final_x, self.goal_y - final_y) 
        
        return 1/(dist+1) 

    def obstacle_score(self, min_dist): 
        safe_zone = 0.35
        
        if min_dist >= safe_zone: 
            return min_dist / (min_dist + safe_zone) 

    def evaluate_score(self, trajectory, v, w, ox, oy):
        spinnono=0.0 
        if abs(v) < 0.05 and abs(w) > 0.3:
         spinnono = 1.0 


        final_x = trajectory[-1, 0] 
        final_y = trajectory[-1, 1] 
        start_x = trajectory[0, 0]
        start_y = trajectory[0, 1]
        angle = math.atan2(final_y - start_y, final_x - start_x)
        #if angle > (self.cam_half_fov + 15.0):
           #return float('inf')
        min_dist = self.min_dist_points(ox, oy, trajectory)
        
        collision_threshold = 0.35
        if min_dist <collision_threshold:
            return float('inf')
        
        heading = self.heading_score(trajectory)
        velocity = self.velocity_score(v)
        distance = self.distance_to_goal_score(trajectory)
        #omega = self.omega_score(w)
        if len(ox) == 0:
            obstacle = 0.0
        else:
         obstacle = self.obstacle_score(min_dist)
        total = (self.beta * obstacle + 
                 self.gamma * velocity + 
                 self.lamda * distance + spinnono)  # (self.alpha * heading ++ self.delta * omega)
        
        return total

    def get_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return atan2(siny, cosy)

    def normalize_angle(self, angle):
        while angle > pi:
            angle -= 2 * pi
        while angle < -pi:
            angle += 2 * pi
        return angle

    def get_obstacle_points(self):
        ox, oy = [], []

        rx = self.currentpose.position.x
        ry = self.currentpose.position.y
        robot_yaw = self.get_yaw(self.currentpose.orientation)      
        angle = self.scan.angle_min

        for r in self.scan.ranges:
            if not math.isfinite(r) or r < 0.30 or r > 5.0:
                angle += self.scan.angle_increment
                continue

            lx = r * math.cos(angle)
            ly = r * math.sin(angle)
            
            gx = rx + lx * math.cos(robot_yaw) - ly * math.sin(robot_yaw)
            gy = ry + lx * math.sin(robot_yaw) + ly * math.cos(robot_yaw)

            ox.append(gx)
            oy.append(gy)

            angle += self.scan.angle_increment
        ox = ox[::]
        oy = oy[::]

        return ox, oy

    def min_dist_points(self, ox, oy, trajectory):
        if len(ox) == 0:
            return float('inf')
        
        ob = np.column_stack((ox, oy))
        path_xy = trajectory[:, 0:2]
        
        dx = path_xy[:, 0:1] - ob[:, 0]
        dy = path_xy[:, 1:2] - ob[:, 1]
        dist_matrix = np.hypot(dx, dy)
        
        min_dist = np.min(dist_matrix)

        return min_dist
    



def main(args=None):
    rclpy.init(args=args)
    
    dwa_planner = DwaPlanner()
    
    try:
        rclpy.spin(dwa_planner)
    except KeyboardInterrupt:
        pass
    finally:
        dwa_planner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

