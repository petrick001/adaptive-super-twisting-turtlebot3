#!/usr/bin/env python3
"""
estimate_tau_from_logs.py - how well does the first-order velocity-loop model fit the logged data?

The controller assumes   dv/dt = (v_cmd - v)/tau_v   and   dw/dt = (w_cmd - w)/tau_w.
Using only the log (v_cmd, w_cmd, measured v, w) the time constants are estimated by regression over the
entry transient (the only part of a run with large command changes): the change of the measured velocity over
0.3 s windows is regressed on the mean of (command - measured velocity); the slope is 1/tau.

  * on the Gazebo logs the method recovers the measured values (tau_v 0.06-0.09 s, tau_w 0.03-0.04 s, R^2 > 0.98),
  * on the real-robot logs the fit is poor (R^2 below 0.4) because the response is not first order with the assumed
    parameters: in the first seconds the measured turn rate stays far below the commanded one.

    python analysis/estimate_tau_from_logs.py        # prints the tables, writes analysis/output/tau_from_logs.csv
"""
import glob
import os
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def fit(df, cmd, meas, t0, t1, win=0.3):
    d = df[(df.t >= t0) & (df.t <= t1)].reset_index(drop=True)
    step = int(round(win / 0.02))
    xs, ys = [], []
    for i in range(0, len(d) - step, step):
        ys.append((d[meas].iloc[i + step] - d[meas].iloc[i]) / win)
        xs.append((d[cmd].iloc[i:i + step].values - d[meas].iloc[i:i + step].values).mean())
    xs, ys = np.array(xs), np.array(ys)
    k = (xs * ys).sum() / (xs * xs).sum()
    r2 = 1 - ((ys - k * xs) ** 2).sum() / ((ys - ys.mean()) ** 2).sum()
    return (1 / k if k > 0 else float("nan")), float(r2)


def table(pattern, kind):
    rows = []
    for f in sorted(glob.glob(os.path.join(ROOT, pattern))):
        df = pd.read_csv(f)
        if df.t.max() < 100:                       # skip incomplete runs
            continue
        tw, r2w = fit(df, "w_cmd", "w", 0.0, 6.0)
        tv, r2v = fit(df, "v_cmd", "v", 0.0, 3.0)
        s = df[(df.t > 0.5) & (df.t < 3.0)]
        rows.append(dict(kind=kind, file=os.path.basename(f), tau_v=tv, r2_v=r2v, tau_w=tw, r2_w=r2w,
                         w_cmd_mean_0p5_3=s.w_cmd.mean(), w_meas_mean_0p5_3=s.w.mean()))
    return pd.DataFrame(rows)


def main():
    G = table("data/gazebo/*.csv", "gazebo")
    R = table("data/real/real_circle_*_full_*.csv", "real")
    out = pd.concat([G, R])
    os.makedirs(os.path.join(HERE, "output"), exist_ok=True)
    out.to_csv(os.path.join(HERE, "output", "tau_from_logs.csv"), index=False)
    pd.set_option("display.width", 200)
    print(out.round(3).to_string(index=False))
    for name, df in (("Gazebo", G), ("Real robot", R)):
        print(f"\n{name}: mean commanded w {df.w_cmd_mean_0p5_3.mean():+.2f} rad/s, mean measured w "
              f"{df.w_meas_mean_0p5_3.mean():+.2f} rad/s  (t = 0.5-3 s, {len(df)} runs); "
              f"median tau_v {df.tau_v.median():.2f} s, median R^2(v) {df.r2_v.median():.2f}")


if __name__ == "__main__":
    main()
