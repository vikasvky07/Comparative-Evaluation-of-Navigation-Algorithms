
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Twist
from scipy.optimize import minimize
import numpy as np
import math
 
 
class MPCNode(Node):
    WAYPOINTS = [(8.0,10.0),(16.0,-10.0),(24.0,9.0),(29.0,-10.0)]
 
    def __init__(self):
        super().__init__('mpc_node')
        self.N   = 6
        self.dt  = 0.15
        self.Q_dist = 3.0; self.Q_head = 1.5
        self.R_v    = 0.05; self.R_w   = 0.1
        self.v_max =  0.5;  self.v_min =  0.05
        self.w_max =  1.5;  self.w_min = -1.5
 
        self.local_x = None; self.local_y = None
        self.current_wp = 0
        self.goal_age   = 0
        self.goal_ever_received = False
        self.x = 0.0; self.y = 0.0; self.yaw = 0.0
        self.goal_reached = False
        self.last_u = np.array([0.3, 0.0] * self.N)
        self.last_local_dist = 99.0
        self.no_progress = 0
 
        self.create_subscription(Odometry, '/odom',       self.odom_cb, 10)
        self.create_subscription(Point,    '/local_goal', self.goal_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/pid_cmd_vel', 10)
        self.create_timer(0.15, self.loop)
        self.get_logger().info('MPC Node started (SLSQP)')
 
    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
 
    def goal_cb(self, msg):
        new_wp = int(msg.z)
        if new_wp != self.current_wp:
            self.last_u = np.array([0.3, 0.0] * self.N)
            self.no_progress = 0; self.last_local_dist = 99.0
            self.get_logger().info(f'MPC WP → {new_wp+1}')
        self.local_x    = msg.x; self.local_y = msg.y
        self.current_wp = new_wp
        self.goal_age   = 0
        self.goal_ever_received = True
 
    def predict(self, u, rx, ry, ryaw):
        states = []; cx, cy, cyaw = rx, ry, ryaw
        for i in range(self.N):
            v = float(np.clip(u[2*i],   self.v_min, self.v_max))
            w = float(np.clip(u[2*i+1], self.w_min, self.w_max))
            cx += v*math.cos(cyaw)*self.dt
            cy += v*math.sin(cyaw)*self.dt
            cyaw += w*self.dt
            states.append((cx, cy, cyaw))
        return states
 
    def cost(self, u):
        total = 0.0
        for i, (cx, cy, cyaw) in enumerate(
                self.predict(u, self.x, self.y, self.yaw)):
            dx = self.local_x - cx; dy = self.local_y - cy
            total += (self.Q_dist*(dx**2+dy**2) +
                      self.Q_head*math.sin(math.atan2(dy,dx)-cyaw)**2 +
                      self.R_v*u[2*i]**2 + self.R_w*u[2*i+1]**2)
        return total
 
    def _solve(self):
        bounds = [(self.v_min, self.v_max),
                  (self.w_min, self.w_max)] * self.N
        u0 = np.roll(self.last_u, -2)
        u0[-2] = 0.3; u0[-1] = 0.0
        result = minimize(self.cost, u0, method='SLSQP',
                          bounds=bounds,
                          options={'maxiter': 80, 'ftol': 1e-4})
        return result.x if result.success else u0
 
    def loop(self):
        if self.goal_reached: return
 
        fx, fy = self.WAYPOINTS[-1]
        if math.sqrt((fx-self.x)**2+(fy-self.y)**2) < 0.6:
            self.get_logger().info('All goals reached!')
            self.cmd_pub.publish(Twist()); self.goal_reached = True; return
 
        if not self.goal_ever_received:
            self.get_logger().info('Waiting for global planner...',
                                   throttle_duration_sec=3.0)
            return
 
        self.goal_age += 1
        if self.goal_age > 15:
            cmd = Twist(); cmd.linear.x = 0.05
            self.cmd_pub.publish(cmd)
            self.get_logger().warn('Stale goal', throttle_duration_sec=2.0)
            return
 
        local_dist = math.sqrt((self.local_x-self.x)**2 +
                               (self.local_y-self.y)**2)
 
        # FIX: removed the local_dist < 0.5 creep mode entirely
        # That was the cause of waypoint stopping — MPC would creep at 0.15 m/s
        # then the optimizer warm-start from creep gave bad solutions
        # Now just let SLSQP handle everything including close-range
 
        # Progress tracking
        if local_dist < self.last_local_dist - 0.05:
            self.no_progress = 0; self.last_local_dist = local_dist
        else:
            self.no_progress += 1
 
        if self.no_progress > 35:
            ga = math.atan2(self.local_y-self.y, self.local_x-self.x)
            diff = ga - self.yaw
            while diff >  math.pi: diff -= 2*math.pi
            while diff < -math.pi: diff += 2*math.pi
            cmd = Twist()
            if abs(diff) > 0.3:
                cmd.angular.z = 1.0*(1.0 if diff > 0 else -1.0)
                cmd.linear.x  = 0.1
            else:
                cmd.linear.x = 0.3; self.no_progress = 0
            self.cmd_pub.publish(cmd)
            self.get_logger().warn('MPC recovery', throttle_duration_sec=1.0)
            return
 
        u_opt = self._solve(); self.last_u = u_opt
        v = float(np.clip(u_opt[0], self.v_min, self.v_max))
        w = float(np.clip(u_opt[1], self.w_min, self.w_max))
 
        cmd = Twist(); cmd.linear.x = v; cmd.angular.z = w
        self.cmd_pub.publish(cmd)
        self.get_logger().info(
            f'MPC v:{v:.2f} w:{w:.2f} dist:{local_dist:.2f}',
            throttle_duration_sec=1.0)
 
 
def main(args=None):
    rclpy.init(args=args); node = MPCNode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__ == '__main__': main()
