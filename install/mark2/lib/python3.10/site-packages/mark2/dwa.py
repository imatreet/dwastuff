import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry
import numpy as np
from math import atan2, pi
from rclpy.qos import QoSProfile, QoSReliabilityPolicy


class DwaPlanner(Node):
    def __init__(self):
        super().__init__('dwa')

        # State
        self.scan = None
        self.currentpose = None
        self.currentmotion = None

        # Goal
        self.goal_x = 10.0
        self.goal_y = 10.0

        # Robot limits
        self.max_linear_velocity = 2.0
        self.max_angular_velocity = 0.3
        self.max_linear_acc = 0.5
        self.max_angular_acc = 0.1

        # Timing
        self.dt = 0.05
        self.play_time = 0.5

        # DWA weights (POSITIVE)
        self.alpha = 0.5
        self.beta = 3.5    # obstacle
        self.gamma = 0.05    # velocity
        self.lamda = 0.07    # goal distance

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # Subscriptions
        self.create_subscription(
            Float32MultiArray,
            '/minimum_distance',
            self.laser_scan_callback,
            10
        )

        self.create_subscription(
            Odometry,
            '/mavros/local_position/odom',
            self.odom_callback,
            qos
        )

        # Publisher
        self.cmd_pub = self.create_publisher(
            Twist,
            '/mavros/setpoint_velocity/cmd_vel_unstamped',
            qos
        )

        # Control loop
        self.timer = self.create_timer(0.01, self.control_loop)

    

    def laser_scan_callback(self, msg):
        self.scan = msg

    def odom_callback(self, msg):
        self.currentpose = msg.pose.pose
        self.currentmotion = msg.twist.twist


    def control_loop(self):
        if self.scan is None or self.currentpose is None or self.currentmotion is None:
            return

        ox, oy = self.get_obstacle_points()

        trajectories, velocities, angular_vels = self.velocity_analysis()

        best_score = -float('inf')
        best_v = 0.0
        best_w = 0.0
        dist_to_goal = math.hypot(self.goal_x - self.currentpose.position.x, 
                                   self.goal_y - self.currentpose.position.y)
        
        self.get_logger().info(
            f"Robot: ({self.currentpose.position.x:.2f}, {self.currentpose.position.y:.2f}) "
            f"Goal: ({self.goal_x:.2f}, {self.goal_y:.2f}) Dist: {dist_to_goal:.2f}m")
        
        if dist_to_goal < 0.3:
            cmdvel = Twist()
            cmdvel.linear.x = 0.0
            cmdvel.angular.z = 0.0
            self.cmd_pub.publish(cmdvel)
            self.timer.cancel()
            self.get_logger().info('Goal reached!')
            return
        
        for traj, v, w in zip(trajectories, velocities, angular_vels):
            score = self.evaluate_score(traj, v, w, ox, oy)

            if score > best_score:
                best_score = score
                best_v = v
                best_w = w

        self.get_logger().info(
            f'Best v={best_v:.2f}, w={best_w:.2f}, score={best_score:.3f}'
        )

        cmd = Twist()
        cmd.linear.x = best_v
        cmd.angular.z = best_w
        self.cmd_pub.publish(cmd)

    def velocity_analysis(self):
        v_cur = self.currentmotion.linear.x
        w_cur = self.currentmotion.angular.z

        v_min = max(0.0, v_cur - self.max_linear_acc * self.dt)
        v_max = min(self.max_linear_velocity, v_cur + self.max_linear_acc * self.dt)

        w_min = -self.max_angular_velocity
        w_max = self.max_angular_velocity


        v_step = 0.005
        w_step = 0.015

        trajectories, vs, ws = [], [], []

        for v in np.arange(v_min, v_max + 1e-6, v_step):
            for w in np.arange(w_min, w_max + 1e-6, w_step):
                trajectories.append(self.predict_trajectory(v, w))
                vs.append(v)
                ws.append(w)

        return trajectories, vs, ws

    

    def predict_trajectory(self, v, w):
        x = self.currentpose.position.x
        y = self.currentpose.position.y
        yaw = self.get_yaw(self.currentpose.orientation)

        traj = []

        t = 0.0
        while t <= self.play_time:
            yaw += w * self.dt
            x += v * math.cos(yaw) * self.dt
            y += v * math.sin(yaw) * self.dt
            traj.append([x, y])
            t += self.dt

        return np.array(traj)

    

    def evaluate_score(self, traj, v, w, ox, oy):
        min_dist = self.min_dist_points(ox, oy, traj)

        
        if min_dist < 0.3:
            return -float('inf')

        velocity = v / self.max_linear_velocity
        distance = self.distance_to_goal_score(traj)
        if abs(w*self.dt) > 0.75:
            fov_penalty=0.75-abs(w*self.dt)
        else:
            fov_penalty=0.0

        if not math.isfinite(min_dist):
            obstacle = 0.0
        else:
            obstacle = min(min_dist / 0.4, 1.0)

        return (
            self.lamda * distance +
            self.gamma * velocity +
            self.beta * obstacle +
            self.alpha * fov_penalty
        )

    
    def distance_to_goal_score(self, traj):
        dx = self.goal_x - traj[-1, 0]
        dy = self.goal_y - traj[-1, 1]
        return 1.0 / (math.hypot(dx, dy) + 1.0)

    

    def get_obstacle_points(self):
        if self.scan is None:
            return [], []

        ox, oy = [], []

        rx = self.currentpose.position.x
        ry = self.currentpose.position.y
        yaw = self.get_yaw(self.currentpose.orientation)

        angle = -0.75
        inc = 1.5 / len(self.scan.data)

        for r in self.scan.data:
            if not math.isfinite(r) or r < 0.35 or r > 5.0:
                angle += inc
                continue

            gx = rx + r * math.cos(angle + yaw)
            gy = ry + r * math.sin(angle + yaw)

            ox.append(gx)
            oy.append(gy)
            angle += inc

        return ox, oy

    

    def min_dist_points(self, ox, oy, traj):
        if len(ox) == 0:
            return float('inf')

        ob = np.column_stack((ox, oy))
        d = np.linalg.norm(traj[:, None, :] - ob[None, :, :], axis=2)
        return np.min(d)

    

    def get_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return atan2(siny, cosy)




def main(args=None):
    rclpy.init(args=args)
    node = DwaPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
