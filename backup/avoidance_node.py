import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class AvoidanceNode(Node):

    def __init__(self):
        super().__init__('avoidance_node')
        self.safe_distance = 1.0
        self.latest_pid_cmd = Twist()
        self.avoid_counter = 0
        self.cooldown_counter = 0
        self.turn_direction = 1.0

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.pid_sub = self.create_subscription(
            Twist, '/pid_cmd_vel', self.pid_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.publish_cmd)
        self.get_logger().info('Avoidance Node started!')

    def scan_callback(self, msg):
        ranges = list(msg.ranges)
        total = len(ranges)

        if self.avoid_counter > 0 or self.cooldown_counter > 0:
            return

        def get_zone(start, end):
            return [ranges[i] for i in range(start, min(end, total))
                    if ranges[i] != float('inf') and ranges[i] > 0.25]

        front = get_zone(150, 210)
        left  = get_zone(210, 270)
        right = get_zone(90, 150)

        front_min = min(front) if front else 10.0
        left_min  = min(left)  if left  else 10.0
        right_min = min(right) if right else 10.0

        if front_min < self.safe_distance:
            if left_min >= right_min:
                self.turn_direction = 1.0
                self.get_logger().warn(
                    f'AVOID LEFT | F:{front_min:.1f} '
                    f'L:{left_min:.1f} R:{right_min:.1f}')
            else:
                self.turn_direction = -1.0
                self.get_logger().warn(
                    f'AVOID RIGHT | F:{front_min:.1f} '
                    f'L:{left_min:.1f} R:{right_min:.1f}')

            self.avoid_counter = 50
            self.cooldown_counter = 20

    def pid_callback(self, msg):
        self.latest_pid_cmd = msg

    def publish_cmd(self):
        cmd = Twist()
        if self.avoid_counter > 0:
            if self.avoid_counter > 35:
                # Phase 1 (1.5s): Turn sharply
                cmd.linear.x = 0.1
                cmd.angular.z = self.turn_direction * 1.5
            else:
                # Phase 2 (3.5s): Move forward past obstacle
                cmd.linear.x = 0.35
                cmd.angular.z = self.turn_direction * 0.2
            self.avoid_counter -= 1
            if self.avoid_counter == 0:
                self.cooldown_counter = 20
        elif self.cooldown_counter > 0:
            # Cooldown: gentle forward with slight turn
            cmd.linear.x = 0.2
            cmd.angular.z = self.turn_direction * 0.3
            self.cooldown_counter -= 1
            if self.cooldown_counter == 0:
                self.get_logger().info('Avoidance complete — PID resumed')
        else:
            cmd = self.latest_pid_cmd
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = AvoidanceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
