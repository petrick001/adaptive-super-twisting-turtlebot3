#!/usr/bin/env python3
"""ROS 2 node: (adaptive) super-twisting trajectory tracking for TurtleBot3.
Safety features for the real robot: start countdown, stale-odometry stop, tracking-loss stop."""
import csv
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped, PoseStamped, PointStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float64MultiArray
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
        P('t_dist', 25.0)                # model/jump scenarios: time (s) of the single disturbance
        P('t_extra', 15.0)               # model/jump: extra seconds after one period
        P('t_model', 10.0)               # 'both' scenario: time (s) the +20% model error starts
        P('model_dur', 10.0)             # 'both' scenario: how long (s) the model error lasts
        P('jump_dur', 6.0)               # jump scenario: the centre shift lasts this long (s), then the reference returns
        P('trail_join', 0.05)            # m: robot trail starts once the tracking error is below this
        P('trail_laps', 1.0)             # robot trail stops after this many laps from the join point
        P('unc_mode', 'both')            # 'both': tau scaled in drift AND input gain (cancels, old runs); 'drift': only in the drift term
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
        P('live', True)                  # publish /ast/* topics for RViz2 / live plots
        P('w_glitch', 4.0)               # rad/s: odometry twists above this are glitches (yaw wrap) and are ignored
        P('meas_tau', 0.0)               # s: low-pass time constant on measured v, w (0 = off; try 0.1 on the real robot)
        P('max_err', 1.0)                # m : stop if tracking error stays above this for 1 s (after 5 s)

        self.g = lambda n: self.get_parameter(n).value
        self.stamped = self.detect_stamped()
        self.get_logger().info(f"/cmd_vel type: {'TwistStamped' if self.stamped else 'Twist'}")
        msg_t = TwistStamped if self.stamped else Twist
        self.pub = self.create_publisher(msg_t, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.odom_cb, 10)
        self.ref_msg = None
        self.last_phase = 0
        self.last_trail_t = 0.0
        self.trail = None
        if self.g('live'):
            self.pub_ref = self.create_publisher(Path, 'ast/ref_path', 1)
            self.pub_trail = self.create_publisher(Path, 'ast/robot_path', 1)
            self.pub_target = self.create_publisher(PointStamped, 'ast/target', 10)
            self.pub_dbg = self.create_publisher(Float64MultiArray, 'ast/debug', 10)
            self.trail = Path()
            self.trail.header.frame_id = 'odom'
            self.create_timer(1.0, self.publish_ref)      # re-publish so RViz can join at any time
            self.create_timer(0.2, self.publish_trail)

        self.have_odom = False
        self.last_odom = 0.0
        self.x = self.y = self.th = self.v = self.w = 0.0
        self.v_raw = self.w_raw = 0.0
        self.n_glitch = 0
        self.traj = None
        self.t_ready = None
        self.t_join = None
        self.err_since = None
        self.csv = open(self.g('log_file'), 'w', newline='')
        self.wr = csv.writer(self.csv)
        self.wr.writerow(['t', 'phase', 'x', 'y', 'xr', 'yr', 's1', 's2', 'a1', 'a2',
                          'v_cmd', 'w_cmd', 'v', 'w'])
        self.timer = self.create_timer(1.0 / self.g('rate'), self.step)
        self.get_logger().info(f"waiting for /odom ... mode={self.g('mode')} traj={self.g('traj')} "
                               f"scenario={self.g('scenario')}")
        self.get_logger().info(
            "settings | build: one-lap stop, drift-only model error, blower scenario | "
            f"jump=({self.g('jump_dx')},{self.g('jump_dy')}) m for {self.g('jump_dur')} s from t={self.g('t_dist')} s | "
            f"model error x{self.g('unc_scale')} ({self.g('unc_mode')}) for {self.g('model_dur')} s | "
            f"max_odom_age={self.g('max_odom_age')} s")

    def n_periods(self):
        return 1 if self.g('scenario') in ('model', 'jump', 'both', 'blower') else 3

    def t_extra(self):
        return self.g('t_extra') if self.g('scenario') in ('model', 'jump', 'both', 'blower') else 0.0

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

    # ---------------- live visualisation helpers ----------------
    def make_ref_path(self, jumped):
        path = Path()
        path.header.frame_id = 'odom'
        T = self.traj.period
        n = 120
        for k in range(n + 1):
            ref = self.traj.at(T * k / n, jumped=jumped)
            ps = PoseStamped()
            ps.header.frame_id = 'odom'
            ps.pose.position.x, ps.pose.position.y = float(ref[0]), float(ref[1])
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        return path

    def publish_ref(self):
        if self.ref_msg is not None:
            self.ref_msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_ref.publish(self.ref_msg)

    def publish_trail(self):
        if self.trail is not None and self.trail.poses:
            self.trail.header.stamp = self.get_clock().now().to_msg()
            self.pub_trail.publish(self.trail)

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
            if self.g('live'):
                self.ref_msg = self.make_ref_path(False)
                self.publish_ref()
            self.t0 = self.t_prev = now
            T = self.traj.period
            self.get_logger().info(f'RUNNING. one period = {T:.1f} s, total run = {self.n_periods()*T + self.t_extra():.1f} s')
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
        one_lap = self.g('scenario') in ('model', 'jump', 'both', 'blower')
        lap_done = one_lap and self.t_join is not None and t - self.t_join >= self.g('trail_laps') * T
        if lap_done or t >= self.n_periods() * T + self.t_extra():
            self.stop()
            self.get_logger().info(f"finished. log saved to {self.g('log_file')}  "
                                   f"(odometry glitches ignored: {self.n_glitch})")
            raise SystemExit
        scen = self.g('scenario')
        dcode = 0                                  # 0 none, 1 model error, 2 centre jump
        if scen == 'both':
            t_m, t_j = self.g('t_model'), self.g('t_dist')
            in_model = t_m <= t < t_m + self.g('model_dur')
            in_jump = t_j <= t < t_j + self.g('jump_dur')
            phase = 1 if t < t_m else (2 if t < t_j else 3)
            scale = self.g('unc_scale') if in_model else 1.0
            jumped = in_jump
            dcode = 2 if in_jump else (1 if in_model else 0)
        elif scen in ('model', 'jump'):
            phase = 1 if t < self.g('t_dist') else 2
            dur = self.g('jump_dur') if scen == 'jump' else self.g('model_dur')
            if t >= self.g('t_dist') + dur:
                phase = 3                      # disturbance is over (circle back / model error removed)
            scale = self.g('unc_scale') if (scen == 'model' and phase == 2) else 1.0
            jumped = (scen == 'jump' and phase == 2)
            dcode = 1 if (scen == 'model' and phase == 2) else (2 if jumped else 0)
            if phase == 2 and not getattr(self, '_dist_logged', False):
                self._dist_logged = True
                self.get_logger().info(f'DISTURBANCE ({scen}) applied at t={t:.1f} s')
        elif scen == 'blower':                     # one lap, nothing injected: the disturbance is physical (leaf blower)
            phase, scale, jumped = 1, 1.0, False
        else:
            paper = scen == 'paper'
            phase = 1 + int(t // T)
            scale = self.g('unc_scale') if (paper and phase == 2) else 1.0
            jumped = (paper and phase == 3)
            dcode = 1 if (paper and phase == 2) else (2 if jumped else 0)
        if dcode != getattr(self, '_last_dcode', 0):
            names = {0: 'disturbance over', 1: f"MODEL ERROR (x{self.g('unc_scale'):.2f}, mode {self.g('unc_mode')}) applied", 2: 'CENTRE JUMP applied'}
            self.get_logger().info(f'{names[dcode]} at t={t:.1f} s')
            self._last_dcode = dcode
        ref = self.traj.at(t, jumped=jumped)
        v_cmd, w_cmd, s, alpha, (px, py) = self.ctl.compute(
            self.x, self.y, self.th, self.v, self.w, ref, dt,
            tau_scale=scale if self.g('unc_mode') == 'both' else 1.0,
            drift_scale=scale if self.g('unc_mode') == 'drift' else 1.0)

        # ---- tracking-loss guard (after the entry transient)
        err = math.hypot(px - ref[0], py - ref[1])
        if self.t_join is None and err < self.g('trail_join'):
            self.t_join = t                    # robot has reached the circle
        if t > 5.0 and err > self.g('max_err'):
            if self.err_since is None:
                self.err_since = now
            elif now - self.err_since > 1.0:
                self.abort(f'tracking error {err:.2f} m for more than 1 s')
        else:
            self.err_since = None

        if self.g('live'):
            self.last_phase = phase           # the reference circle is never replaced: one circle only
            tp = PointStamped()
            tp.header.frame_id = 'odom'
            tp.point.x, tp.point.y = float(ref[0]), float(ref[1])
            self.pub_target.publish(tp)
            dbg = Float64MultiArray()
            dbg.data = [float(t), float(phase), float(err), float(s[0]), float(s[1]),
                        float(alpha[0]), float(alpha[1]), float(v_cmd), float(w_cmd),
                        float(self.v), float(self.w), float(dcode)]
            self.pub_dbg.publish(dbg)
            if (self.t_join is not None and t - self.t_join < self.g('trail_laps') * T
                    and now - self.last_trail_t >= 0.1):
                self.last_trail_t = now
                ps = PoseStamped()
                ps.header.frame_id = 'odom'
                ps.pose.position.x, ps.pose.position.y = float(px), float(py)
                ps.pose.orientation.w = 1.0
                self.trail.poses.append(ps)
                if len(self.trail.poses) > 3000:
                    del self.trail.poses[0]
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
