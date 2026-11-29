#!/usr/bin/env python3
"""ROS 2 node: (adaptive) super-twisting trajectory tracking for TurtleBot3.
Safety features for the real robot: start countdown, stale-odometry stop, tracking-loss stop."""
import csv
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from ast_tracker.controller import Trajectory, SlidingController


class ASTTracker(Node):
    def __init__(self):
        super().__init__('ast_tracker')
        P = self.declare_parameter
        P('mode', 'ast')                 # 'ast' (proposed) or 'st' (conventional)
        P('traj', 'circle')              # 'circle' (paper) or 'eight' (professor)
        P('scenario', 'paper')           # 'paper': 3 periods (normal / model error / centre jump); 'plain': 3 normal periods
        P('cmd_type', 'auto')            # 'auto' (detect from the robot), 'twist' (Humble) or 'stamped' (Jazzy)
        P('rate', 50.0)
        P('log_file', '/tmp/ast_log.csv')
        # trajectory
        P('R', 1.0); P('A', 0.8); P('b', 0.4)
        P('w_ref', 0.15)                 # rad/s  (circle speed = R*w_ref)
        P('gap', 0.5)                    # circle: robot starts this far outside the circle
        P('offset', 0.2)                 # eight : robot starts this far before the crossing
        P('jump_dx', -0.2); P('jump_dy', -0.2)   # paper: centre shifted at start of period 3
        P('unc_scale', 1.2)              # paper: +20% model error in the FBL during period 2
        # controller
        P('d', 0.12); P('lam', 1.0)
        P('tau_v', 0.08); P('tau_w', 0.05)       # identify with identify_tau!
        P('st_alpha', 0.8); P('st_beta', 0.1)
        P('alpha0', 0.5); P('vartheta', 0.25); P('alpha_min', 0.001)
        P('mu', 0.02); P('kappa', 0.1); P('eps', 0.2); P('z_max', 3.0)
        P('v_max', 0.22); P('w_max', 2.0)
        # safety (real robot)
        P('start_delay', 5.0)            # s of countdown with the robot stopped before the run begins
        P('max_odom_age', 0.5)           # s: stop if no odometry for this long
        P('w_glitch', 4.0)               # rad/s: odometry twists above this are glitches (yaw wrap) and are ignored
        P('meas_tau', 0.0)               # s: low-pass time constant on measured v, w (0 = off; try 0.1 on the real robot)
        P('max_err', 1.0)                # m : stop if tracking error stays above this for 1 s (after 5 s)

        self.g = lambda n: self.get_parameter(n).value
        self.stamped = self.detect_stamped()
        self.get_logger().info(f"/cmd_vel type: {'TwistStamped' if self.stamped else 'Twist'}")
        msg_t = TwistStamped if self.stamped else Twist
        self.pub = self.create_publisher(msg_t, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.odom_cb, 10)

        self.have_odom = False
        self.last_odom = 0.0
        self.x = self.y = self.th = self.v = self.w = 0.0
        self.v_raw = self.w_raw = 0.0
        self.n_glitch = 0
        self.traj = None
        self.t_ready = None
        self.err_since = None
        self.csv = open(self.g('log_file'), 'w', newline='')
        self.wr = csv.writer(self.csv)
        self.wr.writerow(['t', 'phase', 'x', 'y', 'xr', 'yr', 's1', 's2', 'a1', 'a2',
                          'v_cmd', 'w_cmd', 'v', 'w'])
        self.timer = self.create_timer(1.0 / self.g('rate'), self.step)
        self.get_logger().info(f"waiting for /odom ... mode={self.g('mode')} traj={self.g('traj')} "
                               f"scenario={self.g('scenario')}")

    def detect_stamped(self):
        ct = self.g('cmd_type')
        if ct == 'stamped': return True
        if ct == 'twist': return False
        t0 = time.time()
        while time.time() - t0 < 6.0:                      # wait for the robot's /cmd_vel subscriber
            for info in self.get_subscriptions_info_by_topic('/cmd_vel'):
                if info.topic_type.endswith('TwistStamped'): return True
                if info.topic_type.endswith('Twist'): return False
            time.sleep(0.2)
        self.get_logger().error('Nobody is listening on /cmd_vel. Is the robot bringup running '
                                '(and the same ROS_DOMAIN_ID)?')
        raise SystemExit(1)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, m):
        q = m.pose.pose.orientation
        self.th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.x, self.y = m.pose.pose.position.x, m.pose.pose.position.y
        v_new, w_new = m.twist.twist.linear.x, m.twist.twist.angular.z
        if abs(w_new) > self.g('w_glitch') or abs(v_new) > 1.0:
            self.n_glitch += 1                    # bad twist (heading wrap): keep the previous values
        else:
            self.v_raw, self.w_raw = v_new, w_new
        self.have_odom = True
        self.last_odom = self.now()

    def send(self, v, w):
        if self.stamped:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        else:
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
        self.pub.publish(m)

    def stop(self):
        for _ in range(5):
            self.send(0.0, 0.0)

    def abort(self, why):
        self.stop()
        self.get_logger().error(f'STOPPED: {why}')
        raise SystemExit

    def step(self):
        if not self.have_odom:
            return
        now = self.now()
        # ---- countdown with the robot stopped, then anchor everything to the start pose
        if self.t_ready is None:
            self.t_ready = now + self.g('start_delay')
            self.get_logger().info(f"odom OK. Starting in {self.g('start_delay'):.0f} s. "
                                   "Keep clear of the robot. Ctrl+C = stop.")
        if self.traj is None:
            if now < self.t_ready:
                self.send(0.0, 0.0)
                return
            g = self.g
            d = g('d')
            px0, py0 = self.x + d * math.cos(self.th), self.y + d * math.sin(self.th)
            self.traj = Trajectory(g('traj'), px0, py0, self.th, R=g('R'), A=g('A'), b=g('b'),
                                   w=g('w_ref'), gap=g('gap'), offset=g('offset'),
                                   jump=(g('jump_dx'), g('jump_dy')))
            self.ctl = SlidingController(
                mode=g('mode'), d=d, lam=g('lam'), tau_v=g('tau_v'), tau_w=g('tau_w'),
                st_alpha=g('st_alpha'), st_beta=g('st_beta'), alpha0=g('alpha0'),
                vartheta=g('vartheta'), alpha_min=g('alpha_min'), mu=g('mu'),
                kappa=g('kappa'), eps=g('eps'), z_max=g('z_max'),
                v_max=g('v_max'), w_max=g('w_max'))
            self.v, self.w = self.v_raw, self.w_raw
            self.t0 = self.t_prev = now
            T = self.traj.period
            self.get_logger().info(f'RUNNING. one period = {T:.1f} s, total run = {3*T:.1f} s')
            return

        if now - self.last_odom > self.g('max_odom_age'):
            self.abort(f"no odometry for {now - self.last_odom:.1f} s (WiFi / bringup problem?)")

        t = now - self.t0
        dt = min(max(now - self.t_prev, 1e-3), 0.1)
        self.t_prev = now
        mt = self.g('meas_tau')
        if mt > 0:
            a = dt / (mt + dt)
            self.v += a * (self.v_raw - self.v)
            self.w += a * (self.w_raw - self.w)
        else:
            self.v, self.w = self.v_raw, self.w_raw
        T = self.traj.period
        if t >= 3 * T:
            self.stop()
            self.get_logger().info(f"finished. log saved to {self.g('log_file')}  "
                                   f"(odometry glitches ignored: {self.n_glitch})")
            raise SystemExit
        phase = 1 + int(t // T)
        paper = self.g('scenario') == 'paper'
        scale = self.g('unc_scale') if (paper and phase == 2) else 1.0
        ref = self.traj.at(t, jumped=(paper and phase == 3))
        v_cmd, w_cmd, s, alpha, (px, py) = self.ctl.compute(
            self.x, self.y, self.th, self.v, self.w, ref, dt, tau_scale=scale)

        # ---- tracking-loss guard (after the entry transient)
        err = math.hypot(px - ref[0], py - ref[1])
        if t > 5.0 and err > self.g('max_err'):
            if self.err_since is None:
                self.err_since = now
            elif now - self.err_since > 1.0:
                self.abort(f'tracking error {err:.2f} m for more than 1 s')
        else:
            self.err_since = None

        self.send(v_cmd, w_cmd)
        self.wr.writerow([f'{t:.3f}', phase, px, py, ref[0], ref[1], s[0], s[1],
                          alpha[0], alpha[1], v_cmd, w_cmd, self.v, self.w])


def main():
    rclpy.init()
    n = ASTTracker()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if rclpy.ok():
            n.stop()
        n.csv.close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
