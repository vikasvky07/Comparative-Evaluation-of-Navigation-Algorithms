import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
 
class AvoidanceNode(Node):
    def __init__(self):
        super().__init__('avoidance_node')
        self.pid_cmd    = Twist()
        self.state      = 'STARTUP'
        self.startup_ticks = 30
        self.turn_dir   = 1.0
        self.avoid_ctr  = 0
        self.front_min  = 10.0
        self.left_min   = 10.0
        self.right_min  = 10.0
        self.prev_state = 'STARTUP'
 
        self.create_subscription(LaserScan, '/scan',        self.scan_cb, 10)
        self.create_subscription(Twist,     '/pid_cmd_vel', self.pid_cb,  10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.1, self.loop)
        self.get_logger().info('Avoidance Node ready')
 
    def scan_cb(self, msg):
        r = list(msg.ranges); n = len(r)
        def zone(a, b):
            v = [r[i] for i in range(a, min(b, n))
                 if r[i] != float('inf') and r[i] > 0.15]
            return min(v) if v else 10.0
        self.front_min = zone(150, 210)
        self.left_min  = zone(210, 270)
        self.right_min = zone(90,  150)
 
    def pid_cb(self, msg):
        self.pid_cmd = msg
 
    def loop(self):
        cmd = Twist()
 
        if self.state == 'STARTUP':
            self.startup_ticks -= 1
            if self.startup_ticks <= 0:
                self.state = 'PID'
                self.get_logger().info('Avoidance active')
            self.cmd_pub.publish(self.pid_cmd)
            return
 
        f = self.front_min
        l = self.left_min
        r = self.right_min
 
        if self.state == 'PID':
            if f < 0.60:   # only trigger on genuinely close obstacles
                self.turn_dir = 1.0 if l >= r else -1.0
                self.state = 'AVOID'
                if self.state != self.prev_state:
                    self.get_logger().warn(f'OBSTACLE {f:.2f}m → {"L" if self.turn_dir>0 else "R"}')
            else:
                cmd = self.pid_cmd
 
        elif self.state == 'AVOID':
            if f < 0.75:
                cmd.linear.x  = 0.15
                cmd.angular.z = self.turn_dir * 0.9
            else:
                self.state    = 'FORWARD'
                self.avoid_ctr = 8
 
        elif self.state == 'FORWARD':
            if self.avoid_ctr > 0:
                cmd.linear.x  = 0.3
                cmd.angular.z = self.pid_cmd.angular.z * 0.3
                self.avoid_ctr -= 1
            else:
                self.state = 'PID'
                cmd = self.pid_cmd
 
        self.prev_state = self.state
        self.cmd_pub.publish(cmd)
 
 
def main(args=None):
    rclpy.init(args=args); node = AvoidanceNode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__ == '__main__': main()
