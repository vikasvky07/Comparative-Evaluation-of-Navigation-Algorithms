
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Point
import math
 
class DWANode(Node):
    def __init__(self):
        super().__init__('dwa_node')
        self.max_v=0.5; self.min_v=0.0; self.max_w=1.5
        self.max_acc_v=0.5; self.max_acc_w=1.5
        self.predict_time=1.0; self.dt=0.1
        self.v_samples=6; self.w_samples=11
        self.alpha=3.5   # heading dominates — reach goal
        self.beta=0.6    # clearance low — stop rejecting valid paths
        self.gamma=0.5   # speed
        self.local_goal_x=None; self.local_goal_y=None; self.current_wp=0
        self.waypoints=[(8.0,10.0),(16.0,-10.0),(24.0,9.0),(29.0,-10.0)]
        self.x=0.0; self.y=0.0; self.yaw=0.0; self.v=0.0; self.w=0.0
        self.ranges=[]; self.angle_min=-math.pi; self.angle_inc=0.0175
        self.goal_reached=False
        self.last_x=0.0; self.last_y=0.0; self.no_progress=0
        self.create_subscription(Odometry,'/odom',self.odom_cb,10)
        self.create_subscription(LaserScan,'/scan',self.scan_cb,10)
        self.create_subscription(Point,'/local_goal',self.goal_cb,10)
        self.cmd_pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.create_timer(0.1,self.loop)
        self.get_logger().info('DWA started')
 
    def odom_cb(self,msg):
        self.x=msg.pose.pose.position.x; self.y=msg.pose.pose.position.y
        q=msg.pose.pose.orientation
        self.yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.v=msg.twist.twist.linear.x; self.w=msg.twist.twist.angular.z
 
    def scan_cb(self,msg):
        self.ranges=list(msg.ranges); self.angle_min=msg.angle_min; self.angle_inc=msg.angle_increment
 
    def goal_cb(self,msg):
        self.local_goal_x=msg.x; self.local_goal_y=msg.y; self.current_wp=int(msg.z)
 
    def dynamic_window(self):
        return (max(self.min_v,self.v-self.max_acc_v*self.dt),
                min(self.max_v,self.v+self.max_acc_v*self.dt),
                max(-self.max_w,self.w-self.max_acc_w*self.dt),
                min(self.max_w,self.w+self.max_acc_w*self.dt))
 
    def simulate(self,v,w):
        traj=[]; x,y,yaw=self.x,self.y,self.yaw; t=0.0
        while t<=self.predict_time:
            x+=v*math.cos(yaw)*self.dt; y+=v*math.sin(yaw)*self.dt; yaw+=w*self.dt
            traj.append((x,y)); t+=self.dt
        return traj
 
    def min_clearance(self,traj):
        if not self.ranges: return 10.0
        min_dist=10.0; n=len(self.ranges)
        sampled=[(i,self.ranges[i]) for i in range(0,n,6)
                 if self.ranges[i]!=float('inf') and self.ranges[i]>0.1]
        for j,(tx,ty) in enumerate(traj):
            if j%4!=0: continue
            for i,d in sampled:
                ang=self.yaw+self.angle_min+i*self.angle_inc
                ox=self.x+d*math.cos(ang); oy=self.y+d*math.sin(ang)
                dist=math.sqrt((tx-ox)**2+(ty-oy)**2)
                if dist<min_dist: min_dist=dist
        return min_dist
 
    def heading_score(self,traj):
        ex,ey=traj[-1]
        desired=math.atan2(self.local_goal_y-ey,self.local_goal_x-ex)
        if len(traj)>=2:
            dx=traj[-1][0]-traj[-2][0]; dy=traj[-1][1]-traj[-2][1]
            fy=math.atan2(dy,dx) if (dx or dy) else self.yaw
        else: fy=self.yaw
        diff=min(abs(desired-fy),2*math.pi-abs(desired-fy))
        return math.pi-diff
 
    def score(self,v,w):
        traj=self.simulate(v,w)
        if not traj: return -float('inf')
        c=self.min_clearance(traj)
        if c<0.13: return -float('inf')   # only reject truly unsafe
        return self.alpha*self.heading_score(traj)+self.beta*c+self.gamma*v
 
    def loop(self):
        if self.goal_reached: return
        fx,fy=self.waypoints[-1]
        if math.sqrt((fx-self.x)**2+(fy-self.y)**2)<0.5:
            self.get_logger().info('All goals reached!')
            self.cmd_pub.publish(Twist()); self.goal_reached=True; return
        if self.local_goal_x is None:
            self.get_logger().info('Waiting for global planner...',throttle_duration_sec=3.0); return
 
        # Progress tracking
        moved=math.sqrt((self.x-self.last_x)**2+(self.y-self.last_y)**2)
        if moved>0.03: self.no_progress=0; self.last_x=self.x; self.last_y=self.y
        else: self.no_progress+=1
 
        # Recovery if stuck >3s
        if self.no_progress>30:
            cmd=Twist()
            ga=math.atan2(self.local_goal_y-self.y,self.local_goal_x-self.x)
            diff=ga-self.yaw
            while diff>math.pi: diff-=2*math.pi
            while diff<-math.pi: diff+=2*math.pi
            if abs(diff)>0.25:
                cmd.angular.z=1.2*(1.0 if diff>0 else -1.0)
            else:
                cmd.linear.x=0.3; self.no_progress=0
            self.cmd_pub.publish(cmd)
            self.get_logger().warn('DWA recovery',throttle_duration_sec=1.0); return
 
        local_dist=math.sqrt((self.local_goal_x-self.x)**2+(self.local_goal_y-self.y)**2)
        if local_dist<0.4:
            cmd=Twist(); cmd.linear.x=0.1; self.cmd_pub.publish(cmd); return
 
        v_min,v_max,w_min,w_max=self.dynamic_window()
        best_score=-float('inf'); best_v=0.0; best_w=0.0
        vs=(v_max-v_min)/max(self.v_samples-1,1)
        ws=(w_max-w_min)/max(self.w_samples-1,1)
        v=v_min
        while v<=v_max+1e-6:
            w=w_min
            while w<=w_max+1e-6:
                s=self.score(v,w)
                if s>best_score: best_score=s; best_v=v; best_w=w
                w+=ws
            v+=vs
 
        if best_score==-float('inf'):
            self.no_progress+=8
            cmd=Twist(); cmd.angular.z=1.0; self.cmd_pub.publish(cmd); return
 
        cmd=Twist(); cmd.linear.x=best_v; cmd.angular.z=best_w
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'DWA v:{best_v:.2f} w:{best_w:.2f} dist:{local_dist:.2f}',throttle_duration_sec=1.0)
 
def main(args=None):
    rclpy.init(args=args); node=DWANode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__=='__main__': main()
