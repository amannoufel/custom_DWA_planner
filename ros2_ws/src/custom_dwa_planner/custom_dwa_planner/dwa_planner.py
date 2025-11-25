import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
import math
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_pose

class DWAPlanner(Node):
    def __init__(self):
        super().__init__('dwa_planner')

        # Parameters
        self.declare_parameter('max_speed', 0.22)
        self.declare_parameter('min_speed', 0.0) # No backward motion for now
        self.declare_parameter('max_yaw_rate', 1.0)
        self.declare_parameter('max_accel', 0.5) # Increased acceleration
        self.declare_parameter('max_dyaw_rate', 2.0) # Increased angular acceleration
        self.declare_parameter('v_reso', 0.01)
        self.declare_parameter('yaw_rate_reso', 0.05) # radians
        self.declare_parameter('dt', 0.1) # Time step for prediction
        self.declare_parameter('predict_time', 3.0) # Increased prediction horizon
        self.declare_parameter('to_goal_cost_gain', 0.5) # Reduced heading cost
        self.declare_parameter('dist_cost_gain', 1.0) # New parameter for distance cost
        self.declare_parameter('smoothness_cost_gain', 0.1) # New parameter for smoothness
        self.declare_parameter('speed_cost_gain', 1.0)
        self.declare_parameter('obstacle_cost_gain', 1.0)
        self.declare_parameter('robot_radius', 0.11)
        self.declare_parameter('goal_tolerance', 0.15)

        # Get parameters
        self.max_speed = self.get_parameter('max_speed').value
        self.min_speed = self.get_parameter('min_speed').value
        self.max_yaw_rate = self.get_parameter('max_yaw_rate').value
        self.max_accel = self.get_parameter('max_accel').value
        self.max_dyaw_rate = self.get_parameter('max_dyaw_rate').value
        self.v_reso = self.get_parameter('v_reso').value
        self.yaw_rate_reso = self.get_parameter('yaw_rate_reso').value
        self.dt = self.get_parameter('dt').value
        self.predict_time = self.get_parameter('predict_time').value
        self.to_goal_cost_gain = self.get_parameter('to_goal_cost_gain').value
        self.dist_cost_gain = self.get_parameter('dist_cost_gain').value
        self.smoothness_cost_gain = self.get_parameter('smoothness_cost_gain').value
        self.speed_cost_gain = self.get_parameter('speed_cost_gain').value
        self.obstacle_cost_gain = self.get_parameter('obstacle_cost_gain').value
        self.robot_radius = self.get_parameter('robot_radius').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value

        # State
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self.scan_data = np.array([])
        self.goal = None # [x, y]

        # Publishers & Subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/dwa_trajectories', 10)
        
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

        # TF Buffer
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Timer
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("DWA Planner Node Started")

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        
        # Quaternion to Euler
        q = msg.pose.pose.orientation
        _, _, self.yaw = self.euler_from_quaternion(q)

        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z

    def euler_from_quaternion(self, q):
        t3 = +2.0 * (q.w * q.z + q.x * q.y)
        t4 = +1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw_z = math.atan2(t3, t4)
        return 0, 0, yaw_z # We only care about yaw for 2D navigation

    def scan_callback(self, msg):
        # Convert scan to list of (x, y) points in robot frame
        # We will just store the raw ranges and angles for now and process in loop or here
        # Processing here is better to save computation in loop
        scan_points = []
        angle = msg.angle_min
        clearance = self.robot_radius + 0.05
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max and r > clearance:
                # Polar to Cartesian (Robot Frame)
                ox = r * math.cos(angle)
                oy = r * math.sin(angle)
                # Transform to World Frame
                wx = self.x + ox * math.cos(self.yaw) - oy * math.sin(self.yaw)
                wy = self.y + ox * math.sin(self.yaw) + oy * math.cos(self.yaw)
                scan_points.append([wx, wy])
            angle += msg.angle_increment
        if scan_points:
            self.scan_data = np.array(scan_points)
        else:
            self.scan_data = np.empty((0, 2))

    def goal_callback(self, msg):
        try:
            # Transform goal to odom frame if needed
            if msg.header.frame_id != 'odom':
                self.get_logger().info(f"Transforming goal from {msg.header.frame_id} to odom")
                # Wait for transform (optional, but good practice if not available immediately)
                # For callbacks, we usually just try lookup
                transform = self.tf_buffer.lookup_transform('odom', msg.header.frame_id, rclpy.time.Time())
                transformed_pose = do_transform_pose(msg.pose, transform)
                self.goal = [transformed_pose.position.x, transformed_pose.position.y]
            else:
                self.goal = [msg.pose.position.x, msg.pose.position.y]
            
            self.get_logger().info(f"New goal received: {self.goal}")
        except Exception as e:
            self.get_logger().error(f"Failed to transform goal: {str(e)}")

    def control_loop(self):
        if self.goal is None:
            return

        # Check if goal reached
        dist_to_goal = math.hypot(self.goal[0] - self.x, self.goal[1] - self.y)
        if dist_to_goal < self.goal_tolerance:
            self.stop_robot()
            # Only log once or periodically to avoid spam
            # self.get_logger().info("Goal Reached!") 
            self.goal = None
            return

        # DWA Calculation
        best_u, best_traj, all_trajs = self.dwa_search()
        
        if best_u == [0.0, 0.0] and not all_trajs:
             self.get_logger().warn("DWA failed to find any trajectory (window empty?)")
        
        # Publish Command
        cmd = Twist()
        cmd.linear.x = best_u[0]
        cmd.angular.z = best_u[1]
        self.cmd_vel_pub.publish(cmd)

        # Visualize
        self.visualize_trajectories(best_traj, all_trajs)

    def stop_robot(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_vel_pub.publish(cmd)

    def dwa_search(self):
        # Dynamic Window
        dw = self.calc_dynamic_window()
        
        best_u = [0.0, 0.0]
        min_cost = float('inf')
        best_traj = []
        all_trajs = []

        # Sample velocities
        # Add epsilon to ensure the upper bound is included if it's a valid step
        epsilon = 1e-5
        
        # Check if we are stuck (window empty or all invalid)
        valid_traj_found = False
        
        for v in np.arange(dw[0], dw[1] + epsilon, self.v_reso):
            for w in np.arange(dw[2], dw[3] + epsilon, self.yaw_rate_reso):
                traj = self.predict_trajectory(self.x, self.y, self.yaw, self.v, self.w, v, w)
                
                # Calculate Cost
                to_goal_cost = self.calc_to_goal_cost(traj)
                speed_cost = self.speed_cost_gain * (self.max_speed - traj[-1][3])
                ob_cost = self.calc_obstacle_cost(traj)
                smoothness_cost = self.smoothness_cost_gain * abs(w) # Penalize high angular velocity for smoother paths

                final_cost = to_goal_cost + speed_cost + ob_cost + smoothness_cost

                all_trajs.append(traj)

                if final_cost != float('inf'):
                    valid_traj_found = True

                if final_cost < min_cost:
                    min_cost = final_cost
                    best_u = [v, w]
                    best_traj = traj
        
        if not valid_traj_found and all_trajs:
             self.get_logger().warn("All trajectories are in collision or invalid!")

        return best_u, best_traj, all_trajs

    def calc_dynamic_window(self):
        # [v_min, v_max, yaw_rate_min, yaw_rate_max]
        
        # Specification limits
        Vs = [self.min_speed, self.max_speed, -self.max_yaw_rate, self.max_yaw_rate]
        
        # Dynamic limits (acceleration)
        # Ensure we can always stop
        # Vd = [self.v - self.max_accel * self.dt,
        #       self.v + self.max_accel * self.dt,
        #       self.w - self.max_dyaw_rate * self.dt,
        #       self.w + self.max_dyaw_rate * self.dt]
        
        # Simplified Dynamic Window: Just use max speed/accel around current v
        # We need to make sure we don't get stuck at v=0 if we want to move
        
        min_v = max(self.min_speed, self.v - self.max_accel * self.dt)
        max_v = min(self.max_speed, self.v + self.max_accel * self.dt)
        
        min_w = max(-self.max_yaw_rate, self.w - self.max_dyaw_rate * self.dt)
        max_w = min(self.max_yaw_rate, self.w + self.max_dyaw_rate * self.dt)
        
        return [min_v, max_v, min_w, max_w]

    def predict_trajectory(self, x, y, yaw, v, w, v_sample, w_sample):
        traj = []
        time = 0.0
        # Current state
        curr_x = x
        curr_y = y
        curr_yaw = yaw
        
        # We assume the robot reaches v_sample, w_sample instantly or we simulate accel?
        # Standard DWA often assumes we command v_sample, w_sample and hold it for predict_time
        # But strictly we should simulate the transition. 
        # For simplicity in this assignment, we assume we command (v_sample, w_sample) and move with it.
        
        while time <= self.predict_time:
            curr_x += v_sample * math.cos(curr_yaw) * self.dt
            curr_y += v_sample * math.sin(curr_yaw) * self.dt
            curr_yaw += w_sample * self.dt
            time += self.dt
            traj.append([curr_x, curr_y, curr_yaw, v_sample, w_sample])
            
        return traj

    def calc_to_goal_cost(self, traj):
        # Cost based on angle to goal of the last point in trajectory
        # Or distance to goal?
        # Standard DWA uses heading difference.
        
        last_x = traj[-1][0]
        last_y = traj[-1][1]
        last_yaw = traj[-1][2]
        
        goal_angle = math.atan2(self.goal[1] - last_y, self.goal[0] - last_x)
        error_angle = abs(math.atan2(math.sin(goal_angle - last_yaw), math.cos(goal_angle - last_yaw)))
        
        # Add distance cost to encourage moving towards goal
        dist_to_goal = math.hypot(self.goal[0] - last_x, self.goal[1] - last_y)
        
        cost = self.to_goal_cost_gain * error_angle + self.dist_cost_gain * dist_to_goal
        return cost

    def calc_obstacle_cost(self, traj):
        # Find minimum distance to any obstacle
        if self.scan_data.size == 0:
            return 0.0

        # traj is list of [x, y, yaw, v, w]
        # Extract just x, y
        traj_points = np.array([p[:2] for p in traj]) # (M, 2)
        
        # Calculate distances between all trajectory points and all scan points
        # scan_data is (N, 2)
        # We want min distance
        
        # Expand dims for broadcasting
        # traj_points: (M, 1, 2)
        # scan_data: (1, N, 2)
        # diff: (M, N, 2)
        
        # If N is large (360), M is ~20. 360*20 = 7200. manageable.
        
        diff = traj_points[:, np.newaxis, :] - self.scan_data[np.newaxis, :, :]
        dists = np.linalg.norm(diff, axis=2) # (M, N)
        
        min_dist = np.min(dists)
        clearance = min_dist - self.robot_radius

        if clearance <= 0.0:
            return float('inf')

        # Only penalize if within a safety margin
        safe_margin = 0.15
        if clearance < safe_margin:
            return self.obstacle_cost_gain * (safe_margin - clearance) / safe_margin
        return 0.0

    def visualize_trajectories(self, best_traj, all_trajs):
        marker_array = MarkerArray()
        
        # Delete old markers
        del_marker = Marker()
        del_marker.action = Marker.DELETEALL
        marker_array.markers.append(del_marker)
        
        # Best Trajectory (Green)
        if best_traj:
            marker = Marker()
            marker.header.frame_id = "odom"
            # Use time 0 to avoid "extrapolation into the future" errors in RViz
            # This tells RViz to use the latest available transform
            marker.header.stamp = rclpy.time.Time().to_msg()
            marker.ns = "best_traj"
            marker.id = 0
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.05
            marker.color.a = 1.0
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            
            for p in best_traj:
                pt = Point()
                pt.x = p[0]
                pt.y = p[1]
                pt.z = 0.0
                marker.points.append(pt)
            marker_array.markers.append(marker)

        # Candidate Trajectories (Red, thinner) - Limit number to avoid lag
        count = 0
        for traj in all_trajs:
            count += 1
            if count % 5 != 0: continue # Downsample visualization

            marker = Marker()
            marker.header.frame_id = "odom"
            marker.header.stamp = rclpy.time.Time().to_msg()
            marker.ns = "candidate_traj"
            marker.id = count
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.01
            marker.color.a = 0.5
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            
            for p in traj:
                pt = Point()
                pt.x = p[0]
                pt.y = p[1]
                pt.z = 0.0
                marker.points.append(pt)
            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = DWAPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
