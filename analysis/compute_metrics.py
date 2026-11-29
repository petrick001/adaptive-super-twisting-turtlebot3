#!/usr/bin/env python3
"""
compute_metrics.py - numerical summary of every logged run.

Usage:  python analysis/compute_metrics.py            # writes analysis/output/metrics_*.csv and *.md

Definitions (all from the CSV logs written by ast_tracker, 50 Hz):
  error e(t)        distance between the robot control point and the reference point [mm],
                    measured with the robot's own wheel odometry
  RMS p1/p2/p3      root-mean-square of e over period 1, 2, 3; the first 8 s of periods 1 and 3
                    are excluded (entry transient and reference jump, respectively)
  entry time        first time after which the 0.5 s running median of e stays below 50 mm
                    until the end of period 1
  jump peak         maximum of e after the reference jump (start of period 3)
  recovery time     time from the start of the jump until the 0.5 s median of e is below
                    max(2 x median(e in period 2), 10 mm) and stays there for at least 5 s;
                    'n/a' if that never happens (e.g. a residual error above the threshold)
  chatter           mean |v_cmd[k] - v_cmd[k-1]| over the run (m/s per 20 ms sample)
  frac |s| > mu     fraction of time (after 15 s) in which max(|s1|,|s2|) exceeds the AST
                    band mu = 0.02, i.e. how often the adaptive gain would be increased
  mean alpha        mean adaptive gain alpha_1 (AST) after 15 s
  glitches          number of odometry glitch events: bursts of |w| > 4 rad/s in the logged measured
                    angular velocity (physically impossible for this robot; heading-wrap artefact)
"""
import glob
import os
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(HERE, "output")
MU = 0.02


def run_metrics(path):
    df = pd.read_csv(path)
    T = float(df.t.max())
    tp = T / 3.0
    df["e"] = np.hypot(df.x - df.xr, df.y - df.yr) * 1000.0
    df["es"] = df.e.rolling(25, center=True, min_periods=1).median()
    r = {}
    for ph in (1, 2, 3):
        seg = df[df.phase == ph]
        if ph != 2:
            seg = seg[seg.t - seg.t.min() > 8.0]
        r[f"rms_p{ph}_mm"] = float(np.sqrt((seg.e ** 2).mean()))
    # entry time
    p1 = df[df.t <= tp]
    above = p1[p1.es >= 50.0]
    r["entry_time_s"] = float(above.t.max()) if len(above) else 0.0
    # jump response (only meaningful if the reference actually jumps)
    ref_p3 = df[df.phase == 3][["xr", "yr"]].mean()
    ref_p1 = df[df.phase == 1][["xr", "yr"]].mean()
    jumped = np.hypot(*(ref_p3.values - ref_p1.values)) > 0.05
    if jumped:
        post = df[df.t >= 2 * tp]
        r["jump_peak_mm"] = float(post.e.max())
        thr = max(2.0 * float(df[df.phase == 2].es.median()), 10.0)
        r["recovery_thr_mm"] = thr
        # recovery: first instant after the peak from which the error stays below thr for 5 s
        pk = float(post.t.values[post.e.values.argmax()])
        cand = post[post.t >= pk].iloc[::5]
        rec = float("nan")
        for t0 in cand.t.values:
            w = post[(post.t >= t0) & (post.t <= t0 + 5.0)]
            if len(w) > 200 and (w.es < thr).all():
                rec = float(t0 - 2 * tp)
                break
        r["recovery_time_s"] = rec
    else:
        r["jump_peak_mm"] = float("nan"); r["recovery_thr_mm"] = float("nan"); r["recovery_time_s"] = float("nan")
    r["max_err_after_entry_mm"] = float(df[df.t > 15].e.max())
    r["chatter_dv"] = float(np.abs(np.diff(df.v_cmd)).mean())
    late = df[df.t > 15]
    r["v_cmd_std"] = float(late.v_cmd.std())
    r["frac_s_gt_mu"] = float(((late.s1.abs() > MU) | (late.s2.abs() > MU)).mean())
    r["alpha_mean"] = float(late.a1.mean())
    tg = df.t[df.w.abs() > 4].values
    r["glitches"] = int(1 + (np.diff(tg) > 1.0).sum()) if len(tg) else 0
    r["duration_s"] = T
    return r


def table(files, labels):
    rows = []
    for f, lab in zip(files, labels):
        m = run_metrics(f)
        m.update(run=lab, file=os.path.basename(f))
        rows.append(m)
    return pd.DataFrame(rows).set_index("run")


def to_md(df, cols, headers, fmt):
    lines = ["| run | " + " | ".join(headers) + " |", "|---|" + "---|" * len(cols)]
    for run, row in df.iterrows():
        cells = []
        for c, f in zip(cols, fmt):
            v = row[c]
            cells.append("n/a" if (isinstance(v, float) and np.isnan(v)) else f.format(v))
        lines.append(f"| {run} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main():
    os.makedirs(OUT, exist_ok=True)
    g = lambda s: os.path.join(ROOT, "data", "gazebo", s)
    r = lambda s: os.path.join(ROOT, "data", "real", s)
    gaz_files = [g("circle_plain_st.csv"), g("circle_plain_ast.csv"), g("circle_paper_st.csv"), g("circle_paper_ast.csv")]
    gaz_lab = ["nominal ST", "nominal AST", "paper ST", "paper AST"]
    real_files = [r("real_circle_plain_st_full_093524.csv"), r("real_circle_plain_ast_full_093926.csv"),
                  r("real_circle_paper_st_full_094231.csv"), r("real_circle_paper_ast_full_094532.csv"),
                  r("real_circle_plain_ast_full_100539.csv")]
    real_lab = ["nominal ST", "nominal AST", "paper ST", "paper AST", "nominal AST + leaf blower"]
    G, R = table(gaz_files, gaz_lab), table(real_files, real_lab)
    # run-to-run variability: all complete nominal ST runs on the real robot (6 repeats were logged)
    rep_files = sorted(glob.glob(r("real_circle_plain_st_full_*.csv")))
    rep = table(rep_files, [os.path.basename(f)[len("real_circle_plain_st_full_"):-4] for f in rep_files])
    rep = rep[rep.duration_s > 120]
    rep.to_csv(os.path.join(OUT, "metrics_real_st_nominal_repeats.csv"))
    stats = rep[["rms_p1_mm", "rms_p2_mm", "rms_p3_mm", "entry_time_s", "chatter_dv", "frac_s_gt_mu"]].agg(["mean", "std"])
    stats.to_csv(os.path.join(OUT, "metrics_real_st_nominal_repeats_summary.csv"))
    G.to_csv(os.path.join(OUT, "metrics_gazebo.csv"))
    R.to_csv(os.path.join(OUT, "metrics_real.csv"))
    cols = ["rms_p1_mm", "rms_p2_mm", "rms_p3_mm", "entry_time_s", "jump_peak_mm", "recovery_time_s", "chatter_dv"]
    heads = ["RMS p1 [mm]", "RMS p2 [mm]", "RMS p3 [mm]", "entry time [s]", "jump peak [mm]", "recovery [s]", "chatter [m/s]"]
    fmt = ["{:.1f}", "{:.1f}", "{:.1f}", "{:.1f}", "{:.0f}", "{:.1f}", "{:.4f}"]
    cols2 = ["frac_s_gt_mu", "alpha_mean", "v_cmd_std", "max_err_after_entry_mm", "glitches"]
    heads2 = ["frac &#124;s&#124; > mu", "mean alpha_1", "std v_cmd [m/s]", "max error after 15 s [mm]", "odometry glitches"]
    fmt2 = ["{:.2f}", "{:.2f}", "{:.3f}", "{:.0f}", "{:d}"]
    with open(os.path.join(OUT, "metrics_tables.md"), "w") as f:
        f.write("### Gazebo simulation\n\n" + to_md(G, cols, heads, fmt) + "\n\n" + to_md(G, cols2, heads2, fmt2) + "\n\n")
        f.write("### Real TurtleBot3\n\n" + to_md(R, cols, heads, fmt) + "\n\n" + to_md(R, cols2, heads2, fmt2) + "\n\n")
        f.write(f"### Repeatability: {len(rep)} complete nominal ST runs on the real robot\n\n" + to_md(rep, cols, heads, fmt) + "\n\n")
        f.write("mean +/- std over these runs: " + ", ".join(f"{h} {stats.loc['mean', c]:.4g} +/- {stats.loc['std', c]:.2g}" for c, h in
                zip(["rms_p1_mm", "rms_p2_mm", "rms_p3_mm", "entry_time_s", "chatter_dv"], ["RMS p1", "RMS p2", "RMS p3", "entry time", "chatter"])) + "\n")
    pd.set_option("display.width", 220)
    print(G[cols + cols2].round(4).to_string()); print(); print(R[cols + cols2].round(4).to_string())


if __name__ == "__main__":
    main()
