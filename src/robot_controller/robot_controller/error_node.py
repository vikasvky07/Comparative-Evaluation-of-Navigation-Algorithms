import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
import math
 
class ErrorNode(Node):
    def __init__(self):
        super().__init__('error_node')
        self.waypoints    = [(8.0,10.0),(16.0,-10.0),(24.0,9.0),(29.0,-10.0)]
        self.current_wp   = 0
        self.goal_reached = False
        self.carrot_x     = None
        self.carrot_y     = None
        self.carrot_wp    = 0
 
        self.x=0.0; self.y=0.0; self.yaw=0.0
 
        self.create_subscription(Odometry, '/odom',       self.odom_cb,   10)
        self.create_subscription(Point,    '/local_goal', self.carrot_cb, 10)
        self.error_pub = self.create_publisher(Point, '/error_topic', 10)
        self.get_logger().info('Error Node started')
 
    def carrot_cb(self, msg):
        self.carrot_x  = msg.x
        self.carrot_y  = msg.y
        self.carrot_wp = int(msg.z)
 
    def odom_cb(self, msg):
        if self.goal_reached:
            # Keep publishing zero error so pid_node stays stopped
            self.error_pub.publish(Point())
            return
 
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(
            2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
 
        # Waypoint advancement — based on actual WP distance
        if self.current_wp < len(self.waypoints):
            gx,gy = self.waypoints[self.current_wp]
            dist_to_wp = math.sqrt((gx-self.x)**2+(gy-self.y)**2)
 
            if dist_to_wp < 1.0:
                if self.current_wp < len(self.waypoints)-1:
                    self.current_wp += 1
                    self.get_logger().info(
                        f'WP{self.current_wp} reached → {self.waypoints[self.current_wp]}')
                else:
                    # FIX: final goal — stop publishing, signal zero error
                    self.get_logger().info('ALL GOALS REACHED!')
                    self.goal_reached = True
                    self.error_pub.publish(Point())  # dist=0 → pid stops
                    return
 
        # Navigation target: carrot if available, else direct WP
        if self.carrot_x is not None:
            tx, ty = self.carrot_x, self.carrot_y
        else:
            tx, ty = self.waypoints[self.current_wp]
 
        dx   = tx - self.x
        dy   = ty - self.y
        dist = math.sqrt(dx**2 + dy**2)
 
        desired = math.atan2(dy, dx)
        heading = desired - self.yaw
        while heading >  math.pi: heading -= 2*math.pi
        while heading < -math.pi: heading += 2*math.pi
 
        out = Point()
        out.x = dist
        out.y = heading
        out.z = float(self.current_wp)
        self.error_pub.publish(out)
 
        self.get_logger().info(
            f'WP{self.current_wp+1}/{len(self.waypoints)} '
            f'dist:{dist:.2f} head:{heading:.2f}',
            throttle_duration_sec=1.0)
 
 
def main(args=None):
    rclpy.init(args=args); node=ErrorNode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__=='__main__': main()
