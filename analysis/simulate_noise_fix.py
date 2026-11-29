#!/usr/bin/env python3
"""
simulate_noise_fix.py - what happens to ST and AST when the simulated odometry is as bad as on the real robot,
and what the two software fixes (glitch rejection, low-pass on the measured velocity) change.

This is a SIMULATION with synthetic noise matched to the real logs (not a hardware experiment):
  * the odometry message arrives at 20 Hz; the measured v and omega are held between messages,
  * v noise: white, std 0.035 m/s;  omega noise: white, std 0.06 rad/s,
  * when the heading wraps through +-pi the measured omega is +-125.6 rad/s for one message (2*pi / 0.05 s),
  * plant: first-order velocity lags with tau = 0.12 s (the controller assumes 0.10 s / 0.09 s).

    python analysis/simulate_noise_fix.py        # prints a table, writes analysis/output/noise_fix.csv
"""
import math
import os
import random
import sys

import numpy as np
import pandas as pd

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "ast_tracker"))
from ast_tracker.controller import SlidingController, Trajectory  # noqa: E402


def run(mode, meas_tau=0.0, reject=False, mu=0.02, seed=1, w_ref=0.15, tau_true=0.12):
    random.seed(seed)
    x = y = th = v = w = 0.0
    dt = 0.02
    ctl = SlidingController(mode=mode, tau_v=0.10, tau_w=0.09, mu=mu)
    tr = Trajectory("circle", x + ctl.d, y, th, w=w_ref)
    n = int(3 * tr.period / dt)
    vm = wm = vf = wf = 0.0
    last_odom, yaw_prev, last_cmd = -1.0, 0.0, 0.0
    err, dv, s_max, alpha = [], [], [], []
    for i in range(n):
        t = i * dt
        if t - last_odom >= 0.05 - 1e-9:                       # one odometry message
            last_odom = t
            vm = v + random.gauss(0, 0.035)
            wm = w + random.gauss(0, 0.06)
            yaw = (th + math.pi) % (2 * math.pi) - math.pi
            if abs(yaw - yaw_prev) > math.pi:                  # heading wrapped
                wm = 125.6 * (1 if yaw < yaw_prev else -1)
            yaw_prev = yaw
            if reject and abs(wm) > 4.0:
                wm = wf                                        # ignore the glitch, keep the last value
        if meas_tau > 0:
            a = dt / (meas_tau + dt)
            vf += a * (vm - vf); wf += a * (wm - wf)
        else:
            vf, wf = vm, wm
        ref = tr.at(t)
        vc, wc, s, al, (px, py) = ctl.compute(x, y, th, vf, wf, ref, dt)
        err.append((t, math.hypot(px - ref[0], py - ref[1])))
        dv.append(abs(vc - last_cmd)); last_cmd = vc
        s_max.append(min(max(abs(s[0]), abs(s[1])), 5.0)); alpha.append(al[0])
        v += dt * (vc - v) / tau_true; w += dt * (wc - w) / tau_true
        x += dt * v * math.cos(th); y += dt * v * math.sin(th); th += dt * w
    k = int(15 / dt)
    e = np.array([e for t, e in err[k:]])
    return {"rms_mm": 1000 * math.sqrt((e ** 2).mean()), "max_err_mm": 1000 * e.max(), "chatter": float(np.mean(dv)),
            "frac_s_gt_mu": float((np.array(s_max[k:]) > mu).mean()), "mean_alpha": float(np.mean(alpha[k:]))}


def avg(**kw):
    rs = [run(seed=s, **kw) for s in (1, 2, 3)]
    return {k: float(np.mean([r[k] for r in rs])) for k in rs[0]}


def main():
    cases = [("A  as logged: noise + glitch, no fix", dict(), ("st", "ast")),
             ("B  glitch rejection only", dict(reject=True), ("st", "ast")),
             ("C  glitch rejection + low-pass 0.1 s", dict(reject=True, meas_tau=0.1), ("st", "ast"))]
    rows = []
    for name, kw, modes in cases:
        for m in modes:
            r = avg(mode=m, **kw); r.update(case=name, controller=m.upper(), mu=0.02); rows.append(r)
    r = avg(mode="ast", reject=True, meas_tau=0.1, mu=0.01); r.update(case="C' as C, AST band mu = 0.01", controller="AST", mu=0.01); rows.append(r)
    df = pd.DataFrame(rows)[["case", "controller", "mu", "rms_mm", "max_err_mm", "chatter", "frac_s_gt_mu", "mean_alpha"]]
    os.makedirs(os.path.join(ROOT, "analysis", "output"), exist_ok=True)
    df.to_csv(os.path.join(ROOT, "analysis", "output", "noise_fix.csv"), index=False)
    print(df.round(4).to_string(index=False))


if __name__ == "__main__":
    main()
