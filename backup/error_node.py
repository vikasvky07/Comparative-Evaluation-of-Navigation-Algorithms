import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
import math

class ErrorNode(Node):
    def __init__(self):
        super().__init__('error_node')
        
        # Goal position (we will change this later)
        self.goal_x = 29.0
        self.goal_y = 00.0
        
        # Subscribe to odometry
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10)
        
        # Publisher for error
        self.error_pub = self.create_publisher(Point, '/error_topic', 10)
        
        self.get_logger().info('Error Node started!')

    def odom_callback(self, msg):
        # Current robot position
        current_x = msg.pose.pose.position.x
        current_y = msg.pose.pose.position.y
        
        # Current robot orientation (yaw)
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        current_yaw = math.atan2(siny, cosy)
        
        # Distance error
        dx = self.goal_x - current_x
        dy = self.goal_y - current_y
        distance_error = math.sqrt(dx**2 + dy**2)
        
        # Heading error
        desired_angle = math.atan2(dy, dx)
        heading_error = desired_angle - current_yaw
        
        # Normalize heading error to [-pi, pi]
        while heading_error > math.pi:
            heading_error -= 2 * math.pi
        while heading_error < -math.pi:
            heading_error += 2 * math.pi
        
        # Publish error
        error_msg = Point()
        error_msg.x = distance_error
        error_msg.y = heading_error
        error_msg.z = 0.0
        self.error_pub.publish(error_msg)
        
        self.get_logger().info(
            f'Distance: {distance_error:.2f}m | Heading: {heading_error:.2f}rad')

def main(args=None):
    rclpy.init(args=args)
    node = ErrorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()