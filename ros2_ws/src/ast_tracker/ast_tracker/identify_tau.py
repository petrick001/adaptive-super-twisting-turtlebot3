#!/usr/bin/env python3
"""Step-response test to measure tau_v and tau_w (time to reach 63.2% of final value).
The robot moves ~0.3 m forward and turns ~1 rad: keep the area clear."""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry


class Ident(Node):
    def __init__(self):
        super().__init__('identify_tau')
        self.declare_parameter('cmd_type', 'auto')   # 'auto' | 'twist' | 'stamped'
        self.declare_parameter('v_step', 0.10)
        self.declare_parameter('w_step', 0.50)
        self.stamped = self.detect_stamped()
        self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.cb, 10)
        self.data = []            # (t, v, w)
        self.t0 = None
        self.create_timer(0.02, self.tick)
        self.v = self.w = 0.0
        self.ready = False

    def detect_stamped(self):
        ct = self.get_parameter('cmd_type').value
        if ct == 'stamped': return True
        if ct == 'twist': return False
        t0 = time.time()
        while time.time() - t0 < 6.0:
            for info in self.get_subscriptions_info_by_topic('/cmd_vel'):
                if info.topic_type.endswith('TwistStamped'): return True
                if info.topic_type.endswith('Twist'): return False
            time.sleep(0.2)
        print('ERROR: nobody is listening on /cmd_vel. Is the robot bringup running (same ROS_DOMAIN_ID)?')
        raise SystemExit(1)

    def cb(self, m):
        self.v, self.w = m.twist.twist.linear.x, m.twist.twist.angular.z
        self.ready = True
        if self.t0 is not None:
            self.data.append((self.now() - self.t0, self.v, self.w))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v, w):
        if self.stamped:
            m = TwistStamped(); m.header.stamp = self.get_clock().now().to_msg()
            m.twist.linear.x, m.twist.angular.z = v, w
        else:
            m = Twist(); m.linear.x, m.angular.z = v, w
        self.pub.publish(m)

    def tick(self):
        if not self.ready:
            return
        if self.t0 is None:
            self.t0 = self.now()
        t = self.now() - self.t0
        vs, ws = self.get_parameter('v_step').value, self.get_parameter('w_step').value
        if t < 1.0:   self.send(0.0, 0.0)
        elif t < 4.0: self.send(vs, 0.0)
        elif t < 6.0: self.send(0.0, 0.0)
        elif t < 9.0: self.send(0.0, ws)
        elif t < 11.0: self.send(0.0, 0.0)
        else:
            self.report(vs, ws)
            raise SystemExit

    @staticmethod
    def tau(data, col, t_start, t_end, step):
        seg = [(t, r[col]) for t, *r in [(d[0], d[1], d[2]) for d in data] if t_start <= t <= t_end]
        # col: 0 -> v, 1 -> w
        tail = [x for t, x in seg if t >= t_end - 0.5]
        final = sum(tail) / len(tail)
        target = 0.632 * final
        for t, x in seg:
            if x >= target:
                return t - t_start, final
        return float('nan'), final

    def report(self, vs, ws):
        tv, vf = self.tau(self.data, 0, 1.0, 4.0, vs)
        tw, wf = self.tau(self.data, 1, 6.0, 9.0, ws)
        print('\n=== RESULT ===')
        if abs(vf) < 0.2 * vs or abs(wf) < 0.2 * ws:
            print('WARNING: the robot barely moved, so these numbers are NOT valid.')
            print('Check that the bringup is running, /cmd_vel is accepted, and the robot is not blocked.')
            return
        print(f'v: commanded {vs}, reached {vf:.3f} m/s, tau_v ~ {tv:.2f} s')
        print(f'w: commanded {ws}, reached {wf:.3f} rad/s, tau_w ~ {tw:.2f} s')
        print(f'Use:  -p tau_v:={tv:.2f} -p tau_w:={tw:.2f}')


def main():
    rclpy.init()
    n = Ident()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if rclpy.ok():
            for _ in range(5):
                n.send(0.0, 0.0)
            n.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
