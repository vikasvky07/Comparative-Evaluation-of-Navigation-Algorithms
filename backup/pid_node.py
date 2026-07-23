import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist


class PIDNode(Node):

    def __init__(self):
        super().__init__('pid_node')

        self.declare_parameter('kp', 1.0)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.1)

        self.kp = self.get_parameter('kp').value
        self.ki = self.get_parameter('ki').value
        self.kd = self.get_parameter('kd').value

        self.prev_distance_error = 0.0
        self.prev_heading_error = 0.0
        self.integral_distance = 0.0
        self.integral_heading = 0.0
        self.prev_time = self.get_clock().now()

        self.error_sub = self.create_subscription(
            Point, '/error_topic', self.error_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/pid_cmd_vel', 10)

        self.get_logger().info('PID Node started!')

    def error_callback(self, msg):
        distance_error = msg.x
        heading_error = msg.y

        if distance_error < 0.1:
            self.stop_robot()
            self.get_logger().info('Goal Reached!')
            return

        current_time = self.get_clock().now()
        dt = (current_time - self.prev_time).nanoseconds / 1e9
        if dt == 0:
            return

        self.integral_distance += distance_error * dt
        derivative_distance = (
            distance_error - self.prev_distance_error) / dt

        linear_output = (self.kp * distance_error +
                         self.ki * self.integral_distance +
                         self.kd * derivative_distance)

        self.integral_heading += heading_error * dt
        derivative_heading = (
            heading_error - self.prev_heading_error) / dt

        angular_output = (self.kp * heading_error +
                          self.ki * self.integral_heading +
                          self.kd * derivative_heading)

        linear_output = max(0.0, min(linear_output, 0.3))
        angular_output = max(-1.0, min(angular_output, 1.0))

        cmd = Twist()
        cmd.linear.x = linear_output
        cmd.angular.z = angular_output
        self.cmd_pub.publish(cmd)

        self.prev_distance_error = distance_error
        self.prev_heading_error = heading_error
        self.prev_time = current_time

        self.get_logger().info(
            f'Kp:{self.kp} | Lin:{linear_output:.2f} | Ang:{angular_output:.2f}')

    def stop_robot(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PIDNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()