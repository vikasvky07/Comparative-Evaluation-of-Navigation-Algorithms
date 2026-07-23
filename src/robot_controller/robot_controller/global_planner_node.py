
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
import math, heapq
 
class GlobalPlannerNode(Node):
    WAYPOINTS  = [(8.0,10.0),(16.0,-10.0),(24.0,9.0),(29.0,-10.0)]
    RES        = 0.35
    RADIUS     = 22.0
    INFLATE    = 0.25
    CARROT     = 1.2
    WP_THRESH  = 0.8
 
    def __init__(self):
        super().__init__('global_planner_node')
        self.x=0.0; self.y=0.0; self.yaw=0.0
        self.ranges=[]; self.angle_min=-math.pi; self.angle_inc=0.0175
        self.current_wp=0; self.path=[]
        self.smooth_x=None; self.smooth_y=None
        self.ALPHA=0.35
        self.no_path_logged = False  # only log A* failure once per stretch
 
        self.create_subscription(Odometry,  '/odom',  self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan',  self.scan_cb, 10)
        self.goal_pub = self.create_publisher(Point,       '/local_goal',  10)
        self.path_pub = self.create_publisher(MarkerArray, '/global_path', 10)
        self.create_timer(2.0, self.replan)
        self.create_timer(0.1, self._publish_carrot)
        self.get_logger().info(f'Global Planner ready — {len(self.WAYPOINTS)} WPs')
 
    def odom_cb(self, msg):
        self.x=msg.pose.pose.position.x; self.y=msg.pose.pose.position.y
        q=msg.pose.pose.orientation
        self.yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if self.current_wp < len(self.WAYPOINTS):
            gx,gy=self.WAYPOINTS[self.current_wp]
            if math.sqrt((gx-self.x)**2+(gy-self.y)**2) < self.WP_THRESH:
                if self.current_wp < len(self.WAYPOINTS)-1:
                    self.current_wp += 1; self.path=[]
                    self.smooth_x=None; self.smooth_y=None
                    self.no_path_logged=False
                    self.get_logger().info(f'WP{self.current_wp+1}')
 
    def scan_cb(self, msg):
        self.ranges=list(msg.ranges)
        self.angle_min=msg.angle_min
        self.angle_inc=msg.angle_increment
 
    def _build_grid(self):
        res=self.RES; R=self.RADIUS; n=int(2*R/res)+1
        grid=[[False]*n for _ in range(n)]
        ox=self.x-R; oy=self.y-R
        inf_cells=max(1,int(self.INFLATE/res))
        for i,d in enumerate(self.ranges):
            if d==float('inf') or d<0.15 or d>R*1.3: continue
            ang=self.yaw+self.angle_min+i*self.angle_inc
            r0=int((self.y+d*math.sin(ang)-oy)/res)
            c0=int((self.x+d*math.cos(ang)-ox)/res)
            for dr in range(-inf_cells,inf_cells+1):
                for dc in range(-inf_cells,inf_cells+1):
                    nr,nc=r0+dr,c0+dc
                    if 0<=nr<n and 0<=nc<n: grid[nr][nc]=True
        # Always clear robot's own position
        sr=int((self.y-oy)/res); sc=int((self.x-ox)/res)
        for dr in range(-2,3):
            for dc in range(-2,3):
                nr,nc=sr+dr,sc+dc
                if 0<=nr<n and 0<=nc<n: grid[nr][nc]=False
        return grid,ox,oy,n
 
    def _astar(self, grid,sr,sc,gr,gc,n):
        if not(0<=gr<n and 0<=gc<n): return []
        if grid[gr][gc]:
            best=None; bd=float('inf')
            for dr in range(-8,9):
                for dc in range(-8,9):
                    nr,nc=gr+dr,gc+dc
                    if 0<=nr<n and 0<=nc<n and not grid[nr][nc]:
                        d=dr*dr+dc*dc
                        if d<bd: bd=d; best=(nr,nc)
            if best: gr,gc=best
            else: return []
        heap=[(0.0,sr,sc)]; came={}; g={(sr,sc):0.0}
        dirs=[(-1,0,1),(1,0,1),(0,-1,1),(0,1,1),
              (-1,-1,1.414),(-1,1,1.414),(1,-1,1.414),(1,1,1.414)]
        while heap:
            _,r,c=heapq.heappop(heap)
            if(r,c)==(gr,gc):
                path=[]; cur=(r,c)
                while cur in came: path.append(cur); cur=came[cur]
                path.append((sr,sc)); return list(reversed(path))
            for dr,dc,cost in dirs:
                nr,nc=r+dr,c+dc
                if not(0<=nr<n and 0<=nc<n) or grid[nr][nc]: continue
                ng=g.get((r,c),float('inf'))+cost
                if ng<g.get((nr,nc),float('inf')):
                    g[(nr,nc)]=ng
                    h=math.sqrt((nr-gr)**2+(nc-gc)**2)
                    heapq.heappush(heap,(ng+h,nr,nc))
                    came[(nr,nc)]=(r,c)
        return []
 
    def replan(self):
        if self.current_wp>=len(self.WAYPOINTS) or not self.ranges: return
        gx,gy=self.WAYPOINTS[self.current_wp]
        if math.sqrt((gx-self.x)**2+(gy-self.y)**2)<self.WP_THRESH: return
        grid,ox,oy,n=self._build_grid(); res=self.RES
        sr=int((self.y-oy)/res); sc=int((self.x-ox)/res)
        gr=int((gy-oy)/res);     gc=int((gx-ox)/res)
        if not(0<=sr<n and 0<=sc<n): return
        cells=self._astar(grid,sr,sc,gr,gc,n)
        if not cells:
            # Log only once — not every 2s (was causing red spam)
            if not self.no_path_logged:
                self.get_logger().warn('A* no path — direct goal')
                self.no_path_logged = True
            if not self.path:
                self.path=[(gx,gy)]
        else:
            self.no_path_logged = False
            self.path=[(ox+c*res+res/2, oy+r*res+res/2) for r,c in cells]
            self.get_logger().info(f'A* {len(self.path)} pts')
            self._viz_path()
 
    def _publish_carrot(self):
        if self.current_wp>=len(self.WAYPOINTS): return
        gx,gy=self.WAYPOINTS[self.current_wp]
        msg=Point(); msg.z=float(self.current_wp)
        if not self.path:
            msg.x=gx; msg.y=gy; self.goal_pub.publish(msg); return
        ci=min(range(len(self.path)),
               key=lambda i: math.sqrt((self.path[i][0]-self.x)**2+
                                       (self.path[i][1]-self.y)**2))
        traveled=0.0; px,py=self.x,self.y
        raw_x=gx; raw_y=gy
        for wx,wy in self.path[ci:]:
            seg=math.sqrt((wx-px)**2+(wy-py)**2)
            if traveled+seg>=self.CARROT:
                t=min((self.CARROT-traveled)/max(seg,1e-6),1.0)
                raw_x=px+t*(wx-px); raw_y=py+t*(wy-py)
                break
            traveled+=seg; px,py=wx,wy
        if self.smooth_x is None:
            self.smooth_x=raw_x; self.smooth_y=raw_y
        else:
            self.smooth_x=self.ALPHA*raw_x+(1-self.ALPHA)*self.smooth_x
            self.smooth_y=self.ALPHA*raw_y+(1-self.ALPHA)*self.smooth_y
        msg.x=self.smooth_x; msg.y=self.smooth_y
        self.goal_pub.publish(msg)
 
    def _viz_path(self):
        if not self.path: return
        from geometry_msgs.msg import Point as P
        now=self.get_clock().now().to_msg()
        ma=MarkerArray(); m=Marker()
        m.header.stamp=now; m.header.frame_id='odom'
        m.ns='gpath'; m.id=0; m.type=Marker.LINE_STRIP; m.action=Marker.ADD
        m.scale.x=0.05
        m.color.r=0.0; m.color.g=0.8; m.color.b=0.0; m.color.a=0.7
        m.pose.orientation.w=1.0
        for wx,wy in self.path:
            p=P(); p.x=wx; p.y=wy; p.z=0.05; m.points.append(p)
        ma.markers.append(m); self.path_pub.publish(ma)
 
 
def main(args=None):
    rclpy.init(args=args); node=GlobalPlannerNode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__=='__main__': main()
