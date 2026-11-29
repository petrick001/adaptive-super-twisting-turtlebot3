#!/usr/bin/env python3
"""
plot_results.py - six-panel comparison of two (or more) runs.

    python analysis/plot_results.py data/gazebo/circle_paper_st.csv data/gazebo/circle_paper_ast.csv \
        --out media/figures/fig11_gazebo_paper.png --title "Gazebo, paper scenario" --labels ST AST

(the CSV files come first, then the options; --labels takes one label per file)

Panels: x-y trajectory (relative to the circle centre) | tracking error (log) | sliding variable s1 |
        commanded speed | commanded turn rate | adaptive gains (AST).
Odometry glitch samples (|s| > 5) are removed from the s1 panel; the raw data is untouched.
"""
import argparse
import os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLORS = ["#2e86de", "#f08219", "#2a9d5c", "#9c36b5"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--labels", nargs="+")
    ap.add_argument("--title", default="")
    ap.add_argument("--out", default="comparison.png")
    ap.add_argument("--shade", default="", help="run-time windows 'a-b;c-d' to shade (e.g. disturbances)")
    args = ap.parse_args()
    labels = args.labels or [os.path.splitext(os.path.basename(f))[0] for f in args.csv]

    runs = []
    for f in args.csv:
        df = pd.read_csv(f)
        df["e"] = np.hypot(df.x - df.xr, df.y - df.yr) * 1000.0
        df["es"] = df.e.rolling(25, center=True, min_periods=1).median()
        c = df[df.phase == 1][["xr", "yr"]].mean()
        df["xn"], df["yn"], df["xrn"], df["yrn"] = df.x - c.xr, df.y - c.yr, df.xr - c.xr, df.yr - c.yr
        runs.append(df)
    T = float(runs[0].t.max())
    tp = T / 3

    fig, ax = plt.subplots(2, 3, figsize=(17, 9.4))
    a = ax[0, 0]
    ref = runs[0][runs[0].phase <= 2]
    a.plot(ref.xrn, ref.yrn, "k--", lw=1.2, label="reference")
    for df, lab, c in zip(runs, labels, COLORS):
        a.plot(df.xn, df.yn, color=c, lw=1.4, label=lab)
        a.plot(df.xn.iloc[0], df.yn.iloc[0], "o", mfc="white", mec=c, mew=2, ms=8)
    a.set_aspect("equal"); a.set_title("x-y plane (open circle = start)"); a.set_xlabel("x - x_centre [m]"); a.set_ylabel("y - y_centre [m]")
    a.legend(fontsize=8, loc="upper left")

    a = ax[0, 1]
    for df, lab, c in zip(runs, labels, COLORS):
        a.semilogy(df.t, df.es.clip(lower=0.01), color=c, lw=1.2, label=lab)
    a.set_title("tracking error [mm], 0.5 s running median"); a.set_xlabel("t [s]"); a.legend(fontsize=8)

    a = ax[0, 2]
    for df, lab, c in zip(runs, labels, COLORS):
        s = df.s1.where(df.s1.abs() < 5)
        a.plot(df.t, s, color=c, lw=0.7, label=lab)
    a.set_title("sliding variable s1 [m/s]"); a.set_xlabel("t [s]")

    a = ax[1, 0]
    for df, lab, c in zip(runs, labels, COLORS):
        a.plot(df.t, df.v_cmd, color=c, lw=0.6, label=lab)
    a.set_title("commanded linear velocity v [m/s]"); a.set_xlabel("t [s]")

    a = ax[1, 1]
    for df, lab, c in zip(runs, labels, COLORS):
        a.plot(df.t, df.w_cmd, color=c, lw=0.6, label=lab)
    a.set_title("commanded angular velocity [rad/s]"); a.set_xlabel("t [s]"); a.set_ylim(-1.2, 1.2)

    a = ax[1, 2]
    for df, lab, c in zip(runs, labels, COLORS):
        a.plot(df.t, df.a1, color=c, lw=1.2, label=f"{lab}: alpha_1")
    a.set_title("gain alpha_1 (ST: constant 0.8)"); a.set_xlabel("t [s]"); a.legend(fontsize=8)

    windows = [tuple(map(float, w.split("-"))) for w in filter(None, args.shade.split(";"))]
    for i, a in enumerate(ax.flat):
        a.grid(True, color="#dde1e6")
        if i != 0:
            for k in (1, 2):
                a.axvline(k * tp, color="#999", ls=":", lw=1)
            for (w0, w1) in windows:
                a.axvspan(w0, w1, color="#f0a030", alpha=0.25, lw=0)
    if args.title:
        fig.suptitle(args.title, fontsize=15, fontweight="bold")
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    fig.savefig(args.out, dpi=130)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
