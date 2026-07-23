import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import math, numpy as np
 
try:
    import skfuzzy as fuzz
    from skfuzzy import control as ctrl
    SKFUZZY_OK = True
except ImportError:
    SKFUZZY_OK = False
 
class FuzzyPIDNode(Node):
    WAYPOINTS = [(8.0,10.0),(16.0,-10.0),(24.0,9.0),(29.0,-10.0)]
 
    def __init__(self):
        super().__init__('fuzzy_pid_node')
        if SKFUZZY_OK:
            self.fuzzy_ctrl = self._build()
            self.fuzzy_sim  = ctrl.ControlSystemSimulation(self.fuzzy_ctrl)
            self.get_logger().info('Fuzzy PID started (skfuzzy)')
        else:
            self.fuzzy_ctrl = None
            self.get_logger().info('Fuzzy PID started (manual)')
 
        self.prev_dist = 0.0; self.prev_head = 0.0
        self.integ_dist = 0.0
        self.prev_time  = self.get_clock().now()
        self.local_x = None; self.local_y = None; self.current_wp = 0
        self.x = 0.0; self.y = 0.0; self.yaw = 0.0
        self.front_min = 10.0; self.left_min = 10.0; self.right_min = 10.0
        self.avoid_mode = False; self.avoid_dir = 1.0; self.avoid_timer = 0
        self.goal_reached = False
 
        self.create_subscription(Odometry,  '/odom',       self.odom_cb, 10)
        self.create_subscription(Point,     '/local_goal', self.goal_cb, 10)
        self.create_subscription(LaserScan, '/scan',       self.scan_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/pid_cmd_vel', 10)
        self.get_logger().info('Fuzzy PID waiting...')
 
    def _build(self):
        e_u  = np.arange(0,   30.1, 0.1)
        de_u = np.arange(-5,   5.1, 0.1)
        kp_u = np.arange(0,    4.1, 0.1)
        ki_u = np.arange(0,    0.6, 0.01)
        kd_u = np.arange(0,    0.6, 0.01)
 
        error  = ctrl.Antecedent(e_u,  'error')
        derror = ctrl.Antecedent(de_u, 'derror')
        kp     = ctrl.Consequent(kp_u, 'kp')
        ki     = ctrl.Consequent(ki_u, 'ki')
        kd     = ctrl.Consequent(kd_u, 'kd')
 
        # 3-term triangular MFs — simple, proven, reliable
        error['S'] = fuzz.trimf(e_u,  [0,   0,   8])
        error['M'] = fuzz.trimf(e_u,  [4,   12,  20])
        error['L'] = fuzz.trimf(e_u,  [14,  30,  30])
 
        derror['N'] = fuzz.trimf(de_u, [-5, -5,  0])
        derror['Z'] = fuzz.trimf(de_u, [-2,  0,  2])
        derror['P'] = fuzz.trimf(de_u, [ 0,  5,  5])
 
        kp['L'] = fuzz.trimf(kp_u, [0,   0,   1.5])
        kp['M'] = fuzz.trimf(kp_u, [1,   2,   3])
        kp['H'] = fuzz.trimf(kp_u, [2.5, 4,   4])
 
        ki['L'] = fuzz.trimf(ki_u, [0,    0,    0.2])
        ki['M'] = fuzz.trimf(ki_u, [0.1,  0.3,  0.5])
        ki['H'] = fuzz.trimf(ki_u, [0.4,  0.6,  0.6])
 
        kd['L'] = fuzz.trimf(kd_u, [0,    0,    0.2])
        kd['M'] = fuzz.trimf(kd_u, [0.1,  0.3,  0.5])
        kd['H'] = fuzz.trimf(kd_u, [0.4,  0.6,  0.6])
 
        rules = [
            ctrl.Rule(error['L'] & derror['N'], [kp['H'], ki['L'], kd['L']]),
            ctrl.Rule(error['L'] & derror['Z'], [kp['H'], ki['M'], kd['M']]),
            ctrl.Rule(error['L'] & derror['P'], [kp['H'], ki['L'], kd['H']]),
            ctrl.Rule(error['M'] & derror['N'], [kp['M'], ki['M'], kd['L']]),
            ctrl.Rule(error['M'] & derror['Z'], [kp['M'], ki['M'], kd['M']]),
            ctrl.Rule(error['M'] & derror['P'], [kp['M'], ki['L'], kd['H']]),
            ctrl.Rule(error['S'] & derror['N'], [kp['L'], ki['H'], kd['L']]),
            ctrl.Rule(error['S'] & derror['Z'], [kp['L'], ki['H'], kd['M']]),
            ctrl.Rule(error['S'] & derror['P'], [kp['L'], ki['M'], kd['H']]),
        ]
        return ctrl.ControlSystem(rules)
 
    def _manual(self, e, d):
        e = min(e, 29.9)
        ms = max(0.0, min(1.0, (8-e)/8))
        mm = max(0.0, min((e-4)/8, (20-e)/8))
        ml = max(0.0, min(1.0, (e-14)/16))
        d  = max(-4.9, min(4.9, d))
        mn = max(0.0, min(1.0, -d/5))
        mz = max(0.0, 1.0-abs(d)/2)
        mp = max(0.0, min(1.0, d/5))
        rules = [
            (ml*mn,3.8,0.02,0.02),(ml*mz,3.8,0.3,0.3),(ml*mp,3.8,0.02,0.5),
            (mm*mn,2.0,0.3,0.02), (mm*mz,2.0,0.3,0.3),(mm*mp,2.0,0.1,0.5),
            (ms*mn,0.5,0.5,0.02), (ms*mz,0.5,0.5,0.3),(ms*mp,0.5,0.3,0.5),
        ]
        den = sum(r[0] for r in rules)+1e-9
        return (sum(r[0]*r[1] for r in rules)/den,
                sum(r[0]*r[2] for r in rules)/den,
                sum(r[0]*r[3] for r in rules)/den)
 
    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if self.local_x is not None: self._run()
 
    def goal_cb(self, msg):
        self.local_x = msg.x; self.local_y = msg.y; self.current_wp = int(msg.z)
 
    def scan_cb(self, msg):
        r = list(msg.ranges); n = len(r)
        def z(a, b):
            v = [r[i] for i in range(a, min(b, n))
                 if r[i] != float('inf') and r[i] > 0.15]
            return min(v) if v else 10.0
        self.front_min = z(150, 210)
        self.left_min  = z(210, 270)
        self.right_min = z(90,  150)
 
    def _run(self):
        if self.goal_reached: return
        fx, fy = self.WAYPOINTS[-1]
        if math.sqrt((fx-self.x)**2+(fy-self.y)**2) < 0.6:
            self.get_logger().info('All goals reached!')
            self.cmd_pub.publish(Twist()); self.goal_reached = True; return
 
        cmd = Twist()
        # Obstacle avoidance — simple, same threshold as avoidance_node
        if self.avoid_mode:
            self.avoid_timer -= 1
            if self.front_min > 0.85 and self.avoid_timer <= 0:
                self.avoid_mode = False
            else:
                cmd.linear.x = 0.15; cmd.angular.z = self.avoid_dir * 0.8
                self.cmd_pub.publish(cmd); return
        elif self.front_min < 0.65:
            self.avoid_mode  = True
            self.avoid_dir   = 1.0 if self.left_min >= self.right_min else -1.0
            self.avoid_timer = 20
            cmd.linear.x = 0.15; cmd.angular.z = self.avoid_dir * 0.8
            self.cmd_pub.publish(cmd); return
 
        dx = self.local_x - self.x; dy = self.local_y - self.y
        dist = math.sqrt(dx**2 + dy**2)
        head = math.atan2(dy, dx) - self.yaw
        while head >  math.pi: head -= 2*math.pi
        while head < -math.pi: head += 2*math.pi
 
        now = self.get_clock().now()
        dt  = (now - self.prev_time).nanoseconds / 1e9
        if dt <= 0 or dt > 1.0: self.prev_time = now; return
 
        d_dist = max(-5.0, min(5.0, (dist - self.prev_dist) / dt))
 
        if SKFUZZY_OK and self.fuzzy_ctrl:
            try:
                self.fuzzy_sim.input['error']  = min(dist, 29.9)
                self.fuzzy_sim.input['derror'] = max(-4.9, min(4.9, d_dist))
                self.fuzzy_sim.compute()
                Kp = self.fuzzy_sim.output['kp']
                Ki = self.fuzzy_sim.output['ki']
                Kd = self.fuzzy_sim.output['kd']
            except: Kp, Ki, Kd = self._manual(dist, d_dist)
        else: Kp, Ki, Kd = self._manual(dist, d_dist)
 
        # Anti-windup — only integrate when aligned and closing
        if abs(head) < 0.4 and d_dist < 0:
            self.integ_dist = max(-2.0, min(2.0, self.integ_dist + dist * dt))
        else:
            self.integ_dist *= 0.92
 
        d_head = max(-5.0, min(5.0, (head - self.prev_head) / dt))
 
        linear  = max(0.0, min(0.5, Kp*dist + Ki*self.integ_dist + Kd*d_dist))
        angular = max(-1.5, min(1.5, Kp*head + Kd*d_head))  # no Ki on heading
        linear *= max(0.2, 1.0 - abs(head)/math.pi)          # slow on turns
 
        cmd.linear.x = linear; cmd.angular.z = angular
        self.cmd_pub.publish(cmd)
        self.prev_dist = dist; self.prev_head = head; self.prev_time = now
        self.get_logger().info(
            f'Fuzzy Kp:{Kp:.2f} Ki:{Ki:.3f} Kd:{Kd:.3f} '
            f'lin:{linear:.2f} ang:{angular:.2f} dist:{dist:.2f}',
            throttle_duration_sec=1.0)
 
 
def main(args=None):
    rclpy.init(args=args); node = FuzzyPIDNode(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()
 
if __name__ == '__main__': main()
