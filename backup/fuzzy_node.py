import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl


class FuzzyPIDNode(Node):

    def __init__(self):
        super().__init__('fuzzy_pid_node')
        self.fuzzy_ctrl = self.build_fuzzy_system()
        self.fuzzy_sim = ctrl.ControlSystemSimulation(self.fuzzy_ctrl)
        self.prev_distance_error = 0.0
        self.prev_heading_error = 0.0
        self.integral_distance = 0.0
        self.integral_heading = 0.0
        self.prev_time = self.get_clock().now()

        self.error_sub = self.create_subscription(
            Point, '/error_topic', self.error_callback, 10)
        self.cmd_pub = self.create_publisher(
            Twist, '/pid_cmd_vel', 10)
        self.get_logger().info('Fuzzy PID Node started!')

    def build_fuzzy_system(self):
        error_universe  = np.arange(0, 30.1, 0.1)
        derror_universe = np.arange(-5, 5.1, 0.1)
        kp_universe     = np.arange(0, 4.1, 0.1)
        ki_universe     = np.arange(0, 0.6, 0.01)
        kd_universe     = np.arange(0, 0.6, 0.01)

        error  = ctrl.Antecedent(error_universe,  'error')
        derror = ctrl.Antecedent(derror_universe, 'derror')
        kp = ctrl.Consequent(kp_universe, 'kp')
        ki = ctrl.Consequent(ki_universe, 'ki')
        kd = ctrl.Consequent(kd_universe, 'kd')

        error['SMALL']  = fuzz.trimf(error_universe, [0,   0,   8])
        error['MEDIUM'] = fuzz.trimf(error_universe, [4,  12,  20])
        error['LARGE']  = fuzz.trimf(error_universe, [15, 30,  30])

        derror['NEGATIVE'] = fuzz.trimf(derror_universe, [-5, -5,  0])
        derror['ZERO']     = fuzz.trimf(derror_universe, [-2,  0,  2])
        derror['POSITIVE'] = fuzz.trimf(derror_universe, [ 0,  5,  5])

        kp['LOW']    = fuzz.trimf(kp_universe, [0,   0,   1.5])
        kp['MEDIUM'] = fuzz.trimf(kp_universe, [1,   2,   3])
        kp['HIGH']   = fuzz.trimf(kp_universe, [2.5, 4,   4])

        ki['LOW']    = fuzz.trimf(ki_universe, [0,    0,    0.2])
        ki['MEDIUM'] = fuzz.trimf(ki_universe, [0.1,  0.3,  0.5])
        ki['HIGH']   = fuzz.trimf(ki_universe, [0.4,  0.6,  0.6])

        kd['LOW']    = fuzz.trimf(kd_universe, [0,    0,    0.2])
        kd['MEDIUM'] = fuzz.trimf(kd_universe, [0.1,  0.3,  0.5])
        kd['HIGH']   = fuzz.trimf(kd_universe, [0.4,  0.6,  0.6])

        rules = [
            ctrl.Rule(error['LARGE']  & derror['NEGATIVE'], [kp['HIGH'],   ki['LOW'],    kd['LOW']]),
            ctrl.Rule(error['LARGE']  & derror['ZERO'],     [kp['HIGH'],   ki['MEDIUM'], kd['MEDIUM']]),
            ctrl.Rule(error['LARGE']  & derror['POSITIVE'], [kp['HIGH'],   ki['LOW'],    kd['HIGH']]),
            ctrl.Rule(error['MEDIUM'] & derror['NEGATIVE'], [kp['MEDIUM'], ki['MEDIUM'], kd['LOW']]),
            ctrl.Rule(error['MEDIUM'] & derror['ZERO'],     [kp['MEDIUM'], ki['MEDIUM'], kd['MEDIUM']]),
            ctrl.Rule(error['MEDIUM'] & derror['POSITIVE'], [kp['MEDIUM'], ki['LOW'],    kd['HIGH']]),
            ctrl.Rule(error['SMALL']  & derror['NEGATIVE'], [kp['LOW'],    ki['HIGH'],   kd['LOW']]),
            ctrl.Rule(error['SMALL']  & derror['ZERO'],     [kp['LOW'],    ki['HIGH'],   kd['MEDIUM']]),
            ctrl.Rule(error['SMALL']  & derror['POSITIVE'], [kp['LOW'],    ki['MEDIUM'], kd['HIGH']]),
        ]

        system = ctrl.ControlSystem(rules)
        self.get_logger().info('Fuzzy system built — 9 rules ready!')
        return system

    def error_callback(self, msg):
        distance_error = msg.x
        heading_error  = msg.y

        if distance_error < 0.1:
            self.stop_robot()
            self.get_logger().info('Goal Reached!')
            return

        current_time = self.get_clock().now()
        dt = (current_time - self.prev_time).nanoseconds / 1e9
        if dt == 0 or dt > 1.0:
            self.prev_time = current_time
            return

        d_distance = (distance_error - self.prev_distance_error) / dt
        d_distance = max(-5.0, min(5.0, d_distance))

        try:
            self.fuzzy_sim.input['error']  = min(distance_error, 30.0)
            self.fuzzy_sim.input['derror'] = d_distance
            self.fuzzy_sim.compute()
            Kp = self.fuzzy_sim.output['kp']
            Ki = self.fuzzy_sim.output['ki']
            Kd = self.fuzzy_sim.output['kd']
        except Exception as e:
            self.get_logger().warn(f'Fuzzy error: {e} using defaults')
            Kp, Ki, Kd = 1.0, 0.0, 0.1

        self.integral_distance += distance_error * dt
        self.integral_distance = max(-5.0, min(5.0, self.integral_distance))

        linear_output = (Kp * distance_error +
                         Ki * self.integral_distance +
                         Kd * d_distance)

        self.integral_heading += heading_error * dt
        d_heading = (heading_error - self.prev_heading_error) / dt
        angular_output = (Kp * heading_error +
                          Ki * self.integral_heading +
                          Kd * d_heading)

        linear_output  = max(0.0, min(linear_output,  0.5))
        angular_output = max(-1.5, min(angular_output, 1.5))

        cmd = Twist()
        cmd.linear.x  = linear_output
        cmd.angular.z = angular_output
        self.cmd_pub.publish(cmd)

        self.prev_distance_error = distance_error
        self.prev_heading_error  = heading_error
        self.prev_time           = current_time

        self.get_logger().info(
            f'Fuzzy Kp:{Kp:.2f} Ki:{Ki:.3f} Kd:{Kd:.3f} '
            f'Lin:{linear_output:.2f} Ang:{angular_output:.2f}')

    def stop_robot(self):
        cmd = Twist()
        cmd.linear.x  = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = FuzzyPIDNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
