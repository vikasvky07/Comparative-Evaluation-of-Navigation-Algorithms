import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math
 
class VizNode(Node):
    WAYPOINTS = [(8.0,10.0),(16.0,-10.0),(24.0,9.0),(29.0,-10.0)]
    START     = (0.0, 0.0)
 
    def __init__(self):
        super().__init__('viz_node')
        prev = self.START
        self.ideal_length = 0.0
        for wp in self.WAYPOINTS:
            self.ideal_length += math.sqrt((wp[0]-prev[0])**2+(wp[1]-prev[1])**2)
            prev = wp
 
        self.path_poses   = []   # stores ALL poses — never trimmed
        self.speeds       = []
        self.total_dist   = 0.0
        self.prev_x       = None; self.prev_y = None
        self.current_wp   = 0
        self.front_dist   = 10.0
        self.goal_reached = False
        self.obstacle_count = 0
        self.prev_linear  = 0.5
 
        self.create_subscription(Odometry,  '/odom',        self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan',        self.scan_cb, 10)
        self.create_subscription(Twist,     '/cmd_vel',     self.cmd_cb,  10)
        self.create_subscription(Point,     '/local_goal',  self.goal_cb, 10)
        self.create_subscription(Point,     '/error_topic', self.error_cb,10)
 
        self.path_pub   = self.create_publisher(Path,        '/robot_path',  10)
        self.marker_pub = self.create_publisher(MarkerArray, '/viz_markers', 10)
 
        # FIX: publish path every 1s (not 0.2s) — it's large, no need to spam
        self.create_timer(1.0, self.publish_path)
        self.create_timer(0.2, self.publish_markers)
        self.get_logger().info(f'Viz Node started! Ideal={self.ideal_length:.2f}m')
 
    def scan_cb(self, msg):
        r=list(msg.ranges); n=len(r)
        front=[r[i] for i in range(150,min(210,n)) if r[i]!=float('inf') and r[i]>0.1]
        self.front_dist=min(front) if front else 10.0
 
    def cmd_cb(self, msg):
        if self.prev_linear>=0.15 and msg.linear.x<0.15 and self.front_dist<1.0:
            self.obstacle_count+=1
        self.prev_linear=msg.linear.x
 
    def odom_cb(self, msg):
        x=msg.pose.pose.position.x; y=msg.pose.pose.position.y
        if self.prev_x is not None:
            self.total_dist+=math.sqrt((x-self.prev_x)**2+(y-self.prev_y)**2)
        self.prev_x=x; self.prev_y=y
 
        pose=PoseStamped()
        pose.header.stamp=self.get_clock().now().to_msg()
        pose.header.frame_id='odom'
        pose.pose=msg.pose.pose
        # FIX: store every 5th pose to keep memory reasonable but path permanent
        if len(self.path_poses)==0 or self.total_dist % 0.3 < 0.05:
            self.path_poses.append(pose)
            self.speeds.append(msg.twist.twist.linear.x)
        # NO pop — path is permanent throughout the whole sim
 
        if self.current_wp < len(self.WAYPOINTS):
            gx,gy=self.WAYPOINTS[self.current_wp]
            if math.sqrt((gx-x)**2+(gy-y)**2)<1.5:
                if self.current_wp<len(self.WAYPOINTS)-1:
                    self.current_wp+=1
                else:
                    self.goal_reached=True
 
    def goal_cb(self, msg):
        wp=int(msg.z)
        if wp>self.current_wp: self.current_wp=wp
 
    def error_cb(self, msg):
        wp=int(msg.z)
        if wp>self.current_wp: self.current_wp=wp
        if msg.x<0.3 and wp==len(self.WAYPOINTS)-1: self.goal_reached=True
 
    def publish_path(self):
        # Publish full accumulated path
        if not self.path_poses: return
        path=Path()
        path.header.stamp=self.get_clock().now().to_msg()
        path.header.frame_id='odom'
        path.poses=self.path_poses
        self.path_pub.publish(path)
 
    def publish_markers(self):
        if not self.path_poses: return
        now=self.get_clock().now().to_msg()
        markers=MarkerArray()
        cx=self.path_poses[-1].pose.position.x
        cy=self.path_poses[-1].pose.position.y
 
        # Waypoint spheres + labels
        wp_colors=[(0.0,0.5,1.0),(1.0,1.0,0.0),(1.0,0.5,0.0),(0.0,1.0,0.0)]
        wp_labels=['WP1','WP2','WP3','GOAL']
        for i,((wx,wy),(r,g,b),lbl) in enumerate(zip(self.WAYPOINTS,wp_colors,wp_labels)):
            m=Marker(); m.header.stamp=now; m.header.frame_id='odom'
            m.ns='waypoints'; m.id=i; m.type=Marker.SPHERE; m.action=Marker.ADD
            m.pose.position.x=wx; m.pose.position.y=wy; m.pose.position.z=0.3
            m.pose.orientation.w=1.0; m.scale.x=m.scale.y=m.scale.z=0.6
            m.color.r=r; m.color.g=g; m.color.b=b
            m.color.a=0.25 if i<self.current_wp else 0.9
            markers.markers.append(m)
            t=Marker(); t.header.stamp=now; t.header.frame_id='odom'
            t.ns='wp_labels'; t.id=i+100; t.type=Marker.TEXT_VIEW_FACING; t.action=Marker.ADD
            t.pose.position.x=wx; t.pose.position.y=wy; t.pose.position.z=1.2
            t.pose.orientation.w=1.0; t.scale.z=0.5
            t.color.r=r; t.color.g=g; t.color.b=b; t.color.a=1.0
            t.text=('✓ ' if i<self.current_wp else '')+lbl
            markers.markers.append(t)
 
        # Goal arrow
        if not self.goal_reached and self.current_wp<len(self.WAYPOINTS):
            gx,gy=self.WAYPOINTS[self.current_wp]
            arrow=Marker(); arrow.header.stamp=now; arrow.header.frame_id='odom'
            arrow.ns='goal_arrow'; arrow.id=200; arrow.type=Marker.ARROW; arrow.action=Marker.ADD
            s=Point(); s.x=cx; s.y=cy; s.z=0.3
            e=Point(); e.x=gx; e.y=gy; e.z=0.3
            arrow.points=[s,e]; arrow.scale.x=0.05; arrow.scale.y=0.15; arrow.scale.z=0.15
            arrow.color.r=1.0; arrow.color.g=0.0; arrow.color.b=1.0; arrow.color.a=0.9
            markers.markers.append(arrow)
 
        # Remaining distance
        if self.current_wp<len(self.WAYPOINTS):
            gx,gy=self.WAYPOINTS[self.current_wp]
            dist_rem=math.sqrt((gx-cx)**2+(gy-cy)**2)
            for i in range(self.current_wp,len(self.WAYPOINTS)-1):
                ax,ay=self.WAYPOINTS[i]; bx,by=self.WAYPOINTS[i+1]
                dist_rem+=math.sqrt((bx-ax)**2+(by-ay)**2)
        else:
            dist_rem=0.0
 
        eff_str=f'{self.ideal_length/self.total_dist*100:.0f}%' if self.total_dist>10.0 else '---'
 
        if self.front_dist<0.8:   obs_str='OBSTACLE'; obs_r,obs_g,obs_b=1.0,0.2,0.2
        elif self.front_dist<1.2: obs_str=f'NEAR {self.front_dist:.1f}m'; obs_r,obs_g,obs_b=1.0,0.8,0.0
        else:                     obs_str='Clear'; obs_r,obs_g,obs_b=0.4,1.0,0.4
 
        status='GOAL REACHED!' if self.goal_reached else obs_str
 
        info=Marker(); info.header.stamp=now; info.header.frame_id='odom'
        info.ns='info_text'; info.id=300; info.type=Marker.TEXT_VIEW_FACING; info.action=Marker.ADD
        info.pose.position.x=cx; info.pose.position.y=cy; info.pose.position.z=1.8
        info.pose.orientation.w=1.0; info.scale.z=0.35
        info.color.r=info.color.g=info.color.b=info.color.a=1.0
        info.text=(f'Traveled:  {self.total_dist:.1f}m\n'
                   f'Remaining: {dist_rem:.1f}m\n'
                   f'Efficiency:{eff_str}\n'
                   f'Obstacles: {self.obstacle_count}\n'
                   f'WP: {self.current_wp+1}/{len(self.WAYPOINTS)}\n'
                   f'{status}')
        markers.markers.append(info)
 
        obs_m=Marker(); obs_m.header.stamp=now; obs_m.header.frame_id='odom'
        obs_m.ns='obs_status'; obs_m.id=301; obs_m.type=Marker.TEXT_VIEW_FACING; obs_m.action=Marker.ADD
        obs_m.pose.position.x=cx; obs_m.pose.position.y=cy; obs_m.pose.position.z=0.8
        obs_m.pose.orientation.w=1.0; obs_m.scale.z=0.3
        obs_m.color.r=obs_r; obs_m.color.g=obs_g; obs_m.color.b=obs_b; obs_m.color.a=1.0
        obs_m.text=obs_str
        markers.markers.append(obs_m)
 
        # Speed-colored path dots — permanent, every 10th stored pose
        for i in range(0,len(self.path_poses),3):
            spd=self.speeds[i] if i<len(self.speeds) else 0.0
            dot=Marker(); dot.header.stamp=now; dot.header.frame_id='odom'
            dot.ns='speed_path'; dot.id=400+i; dot.type=Marker.SPHERE; dot.action=Marker.ADD
            dot.pose=self.path_poses[i].pose; dot.pose.position.z=0.05
            dot.scale.x=dot.scale.y=dot.scale.z=0.12
            dot.color.r=max(0.0,1.0-spd*2.5); dot.color.g=min(1.0,spd*2.5); dot.color.b=0.0; dot.color.a=0.8
            markers.markers.append(dot)
 
        # Safety ring
        ring=Marker(); ring.header.stamp=now; ring.header.frame_id='odom'
        ring.ns='safety_ring'; ring.id=500; ring.type=Marker.CYLINDER; ring.action=Marker.ADD
        ring.pose.position.x=cx; ring.pose.position.y=cy; ring.pose.position.z=0.0
        ring.pose.orientation.w=1.0; ring.scale.x=ring.scale.y=2.0; ring.scale.z=0.02
        if self.front_dist<0.8:   ring.color.r=1.0;ring.color.g=0.0;ring.color.b=0.0;ring.color.a=0.35
        elif self.front_dist<1.5: ring.color.r=1.0;ring.color.g=0.8;ring.color.b=0.0;ring.color.a=0.2
        else:                     ring.color.r=0.0;ring.color.g=0.8;ring.color.b=0.0;ring.color.a=0.1
        markers.markers.append(ring)
 
        self.marker_pub.publish(markers)
 
def main(args=None):
    rclpy.init(args=args); node=VizNode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__=='__main__': main()
