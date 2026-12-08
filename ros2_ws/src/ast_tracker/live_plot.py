#!/usr/bin/env python3
"""Live trajectory + error + commands + sliding variables + adaptive gains window for ast_tracker (listens only)."""
import threading, time, math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PointStamped
from std_msgs.msg import Float64MultiArray
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

class Live(Node):
    def __init__(self):
        super().__init__('live_plot')
        self.t0 = None
        self.rx, self.ry = [], []
        self.ref = ([], [])
        self.target = None
        self.segs = []                   # disturbances: [code, start_odom_idx, end_odom_idx|None, start_t]
        self.cur = 0                     # current disturbance code (0 none, 1 model error, 2 centre jump)
        self.join_i = None               # odom index where the robot locks onto the circle
        self.join_thr = 0.05             # [m] tracking error that counts as 'joined'
        self.te, self.err = [], []
        self.s1, self.s2, self.a1, self.a2 = [], [], [], []   # aligned with te
        self.tc, self.v, self.w = [], [], []
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Path, '/ast/ref_path', self.on_ref, 10)
        self.create_subscription(PointStamped, '/ast/target', self.on_target, 10)
        self.create_subscription(Float64MultiArray, '/ast/debug', self.on_dbg, 10)

    def now(self):
        t = time.time()
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def on_odom(self, m):
        self.now()
        self.rx.append(m.pose.pose.position.x)
        self.ry.append(m.pose.pose.position.y)

    def on_cmd(self, m):
        self.tc.append(self.now()); self.v.append(m.linear.x); self.w.append(m.angular.z)

    def on_ref(self, m):
        # Keep ONLY the first reference circle. ast_tracker re-publishes a shifted
        # circle when the 'jump' disturbance hits; we ignore it so one circle stays.
        if self.ref[0]:
            return
        self.ref = ([p.pose.position.x for p in m.poses],
                    [p.pose.position.y for p in m.poses])

    def on_target(self, m):
        self.target = (m.point.x, m.point.y)

    def on_dbg(self, m):
        if len(m.data) > 2:
            self.te.append(self.now()); self.err.append(m.data[2])
            g = lambda i: m.data[i] if len(m.data) > i else 0.0
            self.s1.append(g(3)); self.s2.append(g(4)); self.a1.append(g(5)); self.a2.append(g(6))
            if self.join_i is None and m.data[2] < self.join_thr and self.rx:
                self.join_i = len(self.rx) - 1
            code = int(m.data[11]) if len(m.data) > 11 else 0
            if code != self.cur:
                if self.segs and self.segs[-1][2] is None:
                    self.segs[-1][2] = len(self.rx)           # previous disturbance ended
                if code != 0:
                    self.segs.append([code, len(self.rx), None, self.te[-1]])
                self.cur = code

node_holder = {}

def one_lap(rx, ry, cx, cy):
    """Cut the path after one full revolution (2*pi) around (cx, cy)."""
    if len(rx) < 2:
        return rx, ry
    a = np.unwrap(np.arctan2(np.array(ry) - cy, np.array(rx) - cx))
    done = np.nonzero(np.abs(a - a[0]) >= 2 * math.pi)[0]
    if done.size:
        k = done[0] + 1
        return rx[:k], ry[:k]
    return rx, ry

def main():
    rclpy.init()
    n = Live()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    fig = plt.figure(figsize=(16, 8))
    gs = fig.add_gridspec(2, 3, width_ratios=[1.3, 1, 1])
    ax = fig.add_subplot(gs[:, 0])
    ax2 = fig.add_subplot(gs[0, 1]); ax_s = fig.add_subplot(gs[1, 1])
    ax3 = fig.add_subplot(gs[0, 2]); ax_a = fig.add_subplot(gs[1, 2])
    fig.suptitle('AST tracker - live')
    ax.set_aspect('equal'); ax.grid(True)
    ax.set_xlabel('x odom [m]'); ax.set_ylabel('y odom [m]'); ax.set_title('Top view')
    ref_l, = ax.plot([], [], 'g--', label='reference')
    rob_l, = ax.plot([], [], 'b-', label='robot')
    tgt_p, = ax.plot([], [], 'ro', label='target')
    rob_p, = ax.plot([], [], 'ko', ms=4)
    dist_p, = ax.plot([], [], 'kx', ms=10, mew=2, label='disturbance hits')
    seg_m, = ax.plot([], [], '-', color='darkorange', lw=3, label='model error +20%')
    seg_j, = ax.plot([], [], 'r-', lw=3, label='centre jump')
    dist_tx = ax.text(0.5, 0.02, '', transform=ax.transAxes, ha='center', color='r', fontsize=11)
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.14), ncol=3, fontsize=8)
    ax2.set_title('Tracking error [m]'); ax2.set_xlabel('t [s]'); ax2.grid(True)
    err_l, = ax2.plot([], [], 'k-')
    vlines = []
    ax3.set_title('Commands'); ax3.set_xlabel('t [s]'); ax3.grid(True)
    v_l, = ax3.plot([], [], 'b-', label='v [m/s]')
    w_l, = ax3.plot([], [], 'r-', label='w [rad/s]')
    ax3.legend(loc='upper right')
    ax_s.set_title('Sliding variables s1, s2'); ax_s.set_xlabel('t [s]'); ax_s.grid(True)
    s1_l, = ax_s.plot([], [], 'b-', lw=0.8, label='s1')
    s2_l, = ax_s.plot([], [], 'm-', lw=0.8, label='s2')
    ax_s.legend(loc='upper right')
    ax_a.set_title('Adaptive gains alpha1, alpha2'); ax_a.set_xlabel('t [s]'); ax_a.grid(True)
    a1_l, = ax_a.plot([], [], 'g-', label='alpha1')
    a2_l, = ax_a.plot([], [], 'c-', label='alpha2')
    ax_a.legend(loc='upper right')

    def upd(_):
        ref_l.set_data(*n.ref)
        rx, ry = list(n.rx), list(n.ry)
        j = n.join_i
        if j is None or not n.ref[0]:
            lx, ly = [], []                      # still approaching: draw no path
        else:
            cx, cy = float(np.mean(n.ref[0])), float(np.mean(n.ref[1]))
            lx, ly = one_lap(rx[j:], ry[j:], cx, cy)
        rob_l.set_data(lx, ly)
        segs = [list(g) for g in n.segs]
        parts = {1: ([], []), 2: ([], [])}
        marks_x, marks_y = [], []
        for code, i0, i1, t0 in segs:
            if j is not None and lx:
                a = max(i0 - j, 0)
                b = (i1 - j) if i1 is not None else len(lx)
                if b > a:
                    parts[code][0].extend(lx[a:b] + [float('nan')])
                    parts[code][1].extend(ly[a:b] + [float('nan')])
            if i0 < len(rx):
                marks_x.append(rx[i0]); marks_y.append(ry[i0])
        seg_m.set_data(*parts[1]); seg_j.set_data(*parts[2])
        dist_p.set_data(marks_x, marks_y)
        while len(vlines) < len(segs):
            g = segs[len(vlines)]
            col = 'darkorange' if g[0] == 1 else 'r'
            vlines.append([a_.axvline(g[3], color=col, ls='--') for a_ in (ax2, ax_s, ax3, ax_a)])
        dist_tx.set_text({0: '', 1: 'MODEL ERROR', 2: 'CENTRE JUMP'}[n.cur])
        if rx:
            rob_p.set_data([rx[-1]], [ry[-1]])
        if n.target:
            tgt_p.set_data([n.target[0]], [n.target[1]])
        pts_x = (lx + list(n.ref[0])) if lx else (rx + list(n.ref[0]))
        pts_y = (ly + list(n.ref[1])) if lx else (ry + list(n.ref[1]))
        if pts_x:
            m = 0.15
            ax.set_xlim(min(pts_x) - m, max(pts_x) + m)
            ax.set_ylim(min(pts_y) - m, max(pts_y) + m)
        te, er = list(n.te), list(n.err)
        k = min(len(te), len(er)); te, er = te[:k], er[:k]
        err_l.set_data(te, er)
        tc = list(n.tc); v = list(n.v); w = list(n.w)
        k = min(len(tc), len(v), len(w)); tc, v, w = tc[:k], v[:k], w[:k]
        v_l.set_data(tc, v); w_l.set_data(tc, w)
        S1, S2, A1, A2 = list(n.s1), list(n.s2), list(n.a1), list(n.a2)
        k = min(len(te), len(S1), len(S2), len(A1), len(A2)); tt = te[:k]
        S1, S2, A1, A2 = S1[:k], S2[:k], A1[:k], A2[:k]
        s1_l.set_data(tt, S1); s2_l.set_data(tt, S2); a1_l.set_data(tt, A1); a2_l.set_data(tt, A2)
        for a, x, ys in ((ax2, te, [er]), (ax3, tc, [v, w]), (ax_s, tt, [S1, S2]), (ax_a, tt, [A1, A2])):
            if x:
                a.set_xlim(max(0, x[-1] - 90), max(10, x[-1]))
                lo = min(min(y) for y in ys if y); hi = max(max(y) for y in ys if y)
                if hi > lo:
                    a.set_ylim(lo - 0.05 * (hi - lo), hi + 0.05 * (hi - lo))

    ani = FuncAnimation(fig, upd, interval=100, cache_frame_data=False)
    plt.tight_layout()
    plt.show()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
