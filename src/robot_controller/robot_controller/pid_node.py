
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
import math
 
class PIDNode(Node):
    def __init__(self):
        super().__init__('pid_node')
        self.declare_parameter('kp', 2.0)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.1)
        self.prev_error_d = 0.0; self.prev_error_h = 0.0
        self.integral_d   = 0.0; self.integral_h   = 0.0
        self.prev_time    = self.get_clock().now()
        self.goal_reached = False
        self.create_subscription(Point, '/error_topic', self.error_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/pid_cmd_vel', 10)
        self.get_logger().info('PID Node started')
 
    def error_cb(self, msg):
        if self.goal_reached:
            self.cmd_pub.publish(Twist())
            return
 
        dist = msg.x; head = msg.y; wp = int(msg.z)
 
        # FIX: stop only at final waypoint with tight threshold
        if dist < 0.4 and wp == 3:
            self.cmd_pub.publish(Twist())
            self.goal_reached = True
            self.get_logger().info('GOAL REACHED — stopped!')
            return
 
        now = self.get_clock().now()
        dt  = (now - self.prev_time).nanoseconds / 1e9
        if dt <= 0 or dt > 1.0:
            self.prev_time = now; return
 
        kp = self.get_parameter('kp').value
        ki = self.get_parameter('ki').value
        kd = self.get_parameter('kd').value
 
        self.integral_d = max(-2.0, min(2.0, self.integral_d + dist * dt))
        self.integral_h = max(-1.5, min(1.5, self.integral_h + head * dt))
 
        linear  = kp*dist + ki*self.integral_d + kd*(dist-self.prev_error_d)/dt
        angular = kp*head + ki*self.integral_h + kd*(head-self.prev_error_h)/dt
 
        # Slow on sharp turns — enables thin gap navigation
        # When heading error large, go slow and turn precisely
        head_factor = max(0.25, 1.0 - abs(head) / math.pi)
        linear = max(0.0, min(linear * head_factor, 0.5))
        angular = max(-1.5, min(angular, 1.5))
 
        cmd = Twist(); cmd.linear.x = linear; cmd.angular.z = angular
        self.cmd_pub.publish(cmd)
        self.prev_error_d = dist; self.prev_error_h = head
        self.prev_time = now
        self.get_logger().info(
            f'PID lin:{linear:.2f} ang:{angular:.2f} dist:{dist:.2f} wp:{wp}',
            throttle_duration_sec=1.0)
 
def main(args=None):
    rclpy.init(args=args); node=PIDNode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__=='__main__': main()
