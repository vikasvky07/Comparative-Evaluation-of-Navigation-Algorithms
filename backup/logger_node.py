import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
import csv
import os
import time


class LoggerNode(Node):

    def __init__(self):
        super().__init__('logger_node')

        self.log_dir = os.path.expanduser('~/robot_ws/logs')
        os.makedirs(self.log_dir, exist_ok=True)

        self.declare_parameter('run_label', 'default')
        self.run_label = self.get_parameter('run_label').value

        timestamp = time.strftime('%H%M%S')
        filename = f'{self.run_label}_{timestamp}.csv'
        self.filepath = os.path.join(self.log_dir, filename)

        self.csv_file = open(self.filepath, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow([
            'time', 'distance_error', 'heading_error',
            'linear_vel', 'angular_vel',
            'run_label'
        ])

        self.start_time = self.get_clock().now()
        self.latest_cmd = Twist()

        self.error_sub = self.create_subscription(
            Point, '/error_topic', self.error_callback, 10)
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_callback, 10)

        self.get_logger().info(
            f'Logger started! Saving to {self.filepath}')

    def error_callback(self, msg):
        elapsed = (self.get_clock().now() -
                   self.start_time).nanoseconds / 1e9
        self.writer.writerow([
            round(elapsed, 3),
            round(msg.x, 4),
            round(msg.y, 4),
            round(self.latest_cmd.linear.x, 4),
            round(self.latest_cmd.angular.z, 4),
            self.run_label
        ])
        self.csv_file.flush()

    def cmd_callback(self, msg):
        self.latest_cmd = msg

    def destroy_node(self):
        self.csv_file.close()
        self.get_logger().info(f'Log saved to {self.filepath}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LoggerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()