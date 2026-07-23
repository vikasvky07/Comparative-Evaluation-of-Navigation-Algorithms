
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import csv, os, time, math
 
class LoggerNode(Node):
    def __init__(self):
        super().__init__('logger_node')
        self.log_dir = os.path.expanduser('~/robot_ws/logs')
        os.makedirs(self.log_dir, exist_ok=True)
        self.declare_parameter('run_label','default')
        self.run_label = self.get_parameter('run_label').value
        ts = time.strftime('%H%M%S')
        self.filepath = os.path.join(self.log_dir, f'{self.run_label}_{ts}.csv')
        self.csv_file = open(self.filepath,'w',newline='')
        self.writer   = csv.writer(self.csv_file)
        self.writer.writerow(['time','distance_error','heading_error',
            'linear_vel','angular_vel','run_label','path_length',
            'current_waypoint','obstacle_count','front_obstacle_dist'])
        self.start_time     = self.get_clock().now()
        self.latest_cmd     = Twist()
        self.path_length    = 0.0
        self.prev_x         = None; self.prev_y = None
        self.goal_reached   = False
        self.current_wp     = 0
        self.obstacle_count = 0
        self.prev_linear    = 0.5
        self.front_dist     = 10.0
        self.wp_times       = {}
 
        # FIX: correct waypoints matching actual robot navigation
        self.waypoints  = [(8.0,10.0),(16.0,-10.0),(24.0,9.0),(29.0,-10.0)]
        self.start_pos  = (0.0, 0.0)
 
        self.ideal_length = 0.0
        prev = self.start_pos
        for wp in self.waypoints:
            self.ideal_length += math.sqrt((wp[0]-prev[0])**2+(wp[1]-prev[1])**2)
            prev = wp
 
        self.summary_path = os.path.join(self.log_dir, f'{self.run_label}_summary.txt')
        self.get_logger().info(f'Logger: {self.filepath}')
        self.get_logger().info(f'Ideal path: {self.ideal_length:.2f}m')
 
        self.create_subscription(Point,     '/error_topic', self.error_cb, 10)
        self.create_subscription(Point,     '/local_goal',  self.local_goal_cb, 10)
        self.create_subscription(Twist,     '/cmd_vel',     self.cmd_cb,   10)
        self.create_subscription(Odometry,  '/odom',        self.odom_cb,  10)
        self.create_subscription(LaserScan, '/scan',        self.scan_cb,  10)
        self.create_timer(30.0, self.save_summary)
 
    def scan_cb(self,msg):
        r=list(msg.ranges); n=len(r)
        front=[r[i] for i in range(150,min(210,n)) if r[i]!=float('inf') and r[i]>0.1]
        self.front_dist=min(front) if front else 10.0
 
    def odom_cb(self,msg):
        x=msg.pose.pose.position.x; y=msg.pose.pose.position.y
        if self.prev_x is not None:
            self.path_length+=math.sqrt((x-self.prev_x)**2+(y-self.prev_y)**2)
        self.prev_x=x; self.prev_y=y
 
        # Auto waypoint tracking from odom (for DWA/MPC/Fuzzy)
        if self.current_wp < len(self.waypoints):
            gx,gy = self.waypoints[self.current_wp]
            if math.sqrt((gx-x)**2+(gy-y)**2) < 1.5:
                elapsed = (self.get_clock().now()-self.start_time).nanoseconds/1e9
                if self.current_wp not in self.wp_times:
                    self.wp_times[self.current_wp] = round(elapsed,2)
                    self.get_logger().info(f'WP{self.current_wp+1} reached at {elapsed:.1f}s')
                if self.current_wp < len(self.waypoints)-1:
                    self.current_wp += 1
                elif not self.goal_reached:
                    self.goal_reached = True
                    self.get_logger().info(f'GOAL REACHED at {elapsed:.1f}s!')
                    self.save_summary()
 
        # Log row every odom tick (10Hz) for DWA/MPC/Fuzzy which skip error_topic
        if self.prev_x is not None:
            elapsed=(self.get_clock().now()-self.start_time).nanoseconds/1e9
            gx,gy=self.waypoints[min(self.current_wp,len(self.waypoints)-1)]
            dist_err=math.sqrt((gx-x)**2+(gy-y)**2)
            q=msg.pose.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            head_err=math.atan2(gy-y,gx-x)-yaw
            while head_err>math.pi: head_err-=2*math.pi
            while head_err<-math.pi: head_err+=2*math.pi
            self._write_row(elapsed,dist_err,head_err)
 
    def cmd_cb(self,msg):
        if self.prev_linear>=0.15 and msg.linear.x<0.15 and self.front_dist<1.0:
            self.obstacle_count+=1
        self.prev_linear=msg.linear.x; self.latest_cmd=msg
 
    def error_cb(self,msg):
        # PID/PD/P controllers publish here
        elapsed=(self.get_clock().now()-self.start_time).nanoseconds/1e9
        wp=int(msg.z)
        if wp!=self.current_wp:
            self.current_wp=wp; self.wp_times[wp]=round(elapsed,2)
            self.get_logger().info(f'WP{wp} reached at {elapsed:.1f}s')
        if msg.x<0.3 and wp==len(self.waypoints)-1 and not self.goal_reached:
            self.goal_reached=True; self.wp_times['goal']=round(elapsed,2)
            self.get_logger().info(f'GOAL REACHED at {elapsed:.1f}s!')
            self.save_summary()
        self._write_row(elapsed, round(msg.x,4), round(msg.y,4))
 
    def local_goal_cb(self,msg):
        # DWA/MPC/Fuzzy — update wp index from global planner
        wp=int(msg.z)
        if wp>self.current_wp: self.current_wp=wp
 
    def _write_row(self,elapsed,dist_err,head_err):
        self.writer.writerow([round(elapsed,3),round(dist_err,4),round(head_err,4),
            round(self.latest_cmd.linear.x,4),round(self.latest_cmd.angular.z,4),
            self.run_label,round(self.path_length,3),self.current_wp,
            self.obstacle_count,round(self.front_dist,3)])
        self.csv_file.flush()
 
    def save_summary(self):
        elapsed=(self.get_clock().now()-self.start_time).nanoseconds/1e9
        eff=self.ideal_length/self.path_length*100 if self.path_length>0 else 0.0
        with open(self.summary_path,'w') as f:
            f.write(f'=== {self.run_label} ===\n')
            f.write(f'Run time:        {elapsed:.1f}s\n')
            f.write(f'Path traveled:   {self.path_length:.2f}m\n')
            f.write(f'Ideal path:      {self.ideal_length:.2f}m\n')
            f.write(f'Efficiency:      {eff:.1f}%\n')
            f.write(f'Goal reached:    {self.goal_reached}\n')
            f.write(f'Obstacles hit:   {self.obstacle_count}\n')
            f.write(f'Waypoint times:  {self.wp_times}\n')
        self.get_logger().info('Summary saved!')
 
    def destroy_node(self):
        self.save_summary(); self.csv_file.close(); super().destroy_node()
 
def main(args=None):
    rclpy.init(args=args); node=LoggerNode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__=='__main__': main()
