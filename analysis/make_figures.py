#!/usr/bin/env python3
"""
make_figures.py - every figure of the repository is produced here from the logs in data/.

    python analysis/make_figures.py

Outputs go to media/figures/:
  fig01_block_diagram.png          control architecture
  fig02_geometry.png               start geometry, look-ahead point, reference jump
  fig03_scenario_timeline.png      the three periods of the test
  fig04_trajectories_overlay.png   x-y paths of ST and AST (entry from outside the circle)
  fig05_adaptation_sim_vs_real.png why the adaptive gain decays in simulation but not on the robot
  fig06_odometry_glitch.png        heading-wrap glitch and velocity noise in the real odometry
  fig07_summary_bars.png           RMS error and command chatter, simulation vs real robot
  fig10..fig14_*.png               six-panel comparison plots of each experiment (see plot_results.py)
"""
import os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle, Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
FIG = os.path.join(ROOT, "media", "figures")
os.makedirs(FIG, exist_ok=True)
C_ST, C_AST = "#2e86de", "#f08219"
MU = 0.02

plt.rcParams.update({"font.size": 11, "axes.grid": True, "grid.color": "#dde1e6", "figure.dpi": 100,
                     "axes.spines.top": False, "axes.spines.right": False})


def load(path):
    df = pd.read_csv(os.path.join(ROOT, path))
    df["e"] = np.hypot(df.x - df.xr, df.y - df.yr) * 1000.0
    df["es"] = df.e.rolling(25, center=True, min_periods=1).median()
    c = df[df.phase == 1][["xr", "yr"]].mean()
    df["xn"], df["yn"], df["xrn"], df["yrn"] = df.x - c.xr, df.y - c.yr, df.xr - c.xr, df.yr - c.yr
    return df


RUNS = {
    "gz_nom_st": "data/gazebo/circle_plain_st.csv", "gz_nom_ast": "data/gazebo/circle_plain_ast.csv",
    "gz_pap_st": "data/gazebo/circle_paper_st.csv", "gz_pap_ast": "data/gazebo/circle_paper_ast.csv",
    "re_nom_st": "data/real/real_circle_plain_st_full_093524.csv", "re_nom_ast": "data/real/real_circle_plain_ast_full_093926.csv",
    "re_pap_st": "data/real/real_circle_paper_st_full_094231.csv", "re_pap_ast": "data/real/real_circle_paper_ast_full_094532.csv",
    "re_blow": "data/real/real_circle_plain_ast_full_100539.csv",
}


def box(ax, xy, w, h, text, fc="#eef3fb", ec="#2e5a99", fs=10.5):
    ax.add_patch(FancyBboxPatch(xy, w, h, boxstyle="round,pad=0.02,rounding_size=0.06", fc=fc, ec=ec, lw=1.6))
    ax.text(xy[0] + w / 2, xy[1] + h / 2, text, ha="center", va="center", fontsize=fs)


def arrow(ax, a, b, text="", fs=9.5, rad=0.0, color="#333", off=(0, 0.07)):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=15, lw=1.6, color=color,
                                 connectionstyle=f"arc3,rad={rad}"))
    if text:
        ax.text((a[0] + b[0]) / 2 + off[0], (a[1] + b[1]) / 2 + off[1], text, ha="center", va="bottom", fontsize=fs, color=color)


# ------------------------------------------------------------------------------------------- fig01
def fig_block_diagram():
    fig, ax = plt.subplots(figsize=(13, 6.2))
    ax.set_xlim(0, 13); ax.set_ylim(0, 6.2); ax.axis("off"); ax.grid(False)
    box(ax, (0.2, 3.5), 2.4, 1.2, "reference generator\n$P_r(t),\\ \\dot P_r(t),\\ \\ddot P_r(t)$\n(circle or figure-eight)")
    box(ax, (3.2, 3.5), 2.6, 1.2, "sliding variables\n$s=\\lambda(P-P_r)+\\dot P-\\dot P_r$")
    box(ax, (6.5, 3.5), 3.1, 1.2, "(adaptive) super-twisting\n$w=-\\alpha\\,|s|^{1/2}\\mathrm{sign}(s)+z$\n$\\dot z=-\\beta\\,\\mathrm{sign}(s)$", fc="#fff1e3", ec="#c8650a")
    box(ax, (10.3, 3.5), 2.5, 1.2, "feedback linearisation\n$u=G_0^{-1}(w-\\Phi_0)$\n$u=(v_r,\\ \\omega_r)$")
    box(ax, (10.3, 1.2), 2.5, 1.2, "TurtleBot3\n/cmd_vel $\\to$ wheel loops\n$\\to$ motion", fc="#e9f7ee", ec="#2a8a4f")
    box(ax, (6.5, 1.2), 3.1, 1.2, "odometry (wheel encoders)\n$x,\\ y,\\ \\theta,\\ v,\\ \\omega$", fc="#e9f7ee", ec="#2a8a4f")
    box(ax, (3.2, 1.2), 2.6, 1.2, "look-ahead point\n$P=(x+d\\cos\\theta,\\ y+d\\sin\\theta)$")
    box(ax, (3.2, 0.05), 9.6, 0.7, "AST gain adaptation:  $\\dot\\alpha=\\vartheta\\,\\mathrm{sign}(|s|-\\mu)$ if $\\alpha>\\alpha_m$, else $\\kappa$;   $\\beta=\\varepsilon\\alpha$"
        "      (ST: fixed $\\alpha=0.8,\\ \\beta=0.1$)", fc="#fff1e3", ec="#c8650a", fs=10)
    arrow(ax, (2.6, 4.1), (3.2, 4.1)); arrow(ax, (5.8, 4.1), (6.5, 4.1), "$s$")
    arrow(ax, (9.6, 4.1), (10.3, 4.1), "$w$"); arrow(ax, (11.55, 3.5), (11.55, 2.4), "$v_r,\\omega_r$", off=(0.7, -0.05))
    arrow(ax, (10.3, 1.8), (9.6, 1.8)); arrow(ax, (6.5, 1.8), (5.8, 1.8), "$\\theta$")
    arrow(ax, (4.5, 2.4), (4.5, 3.5), "$P,\\ \\dot P$", off=(0.55, -0.1))
    arrow(ax, (9.6, 2.3), (10.6, 3.5), "$v,\\ \\omega,\\ \\theta$", off=(-0.55, 0.0))
    arrow(ax, (1.4, 4.7), (11.2, 4.7), "$\\dot P_r,\\ \\ddot P_r$ enter $\\Phi_0$", rad=-0.13, off=(0, 0.62), color="#555")
    ax.text(0.2, 5.9, "Control architecture (one loop, 50 Hz)", fontsize=13, fontweight="bold")
    fig.savefig(os.path.join(FIG, "fig01_block_diagram.png"), dpi=170, bbox_inches="tight"); plt.close(fig)


# ------------------------------------------------------------------------------------------- fig02
def fig_geometry():
    fig, ax = plt.subplots(figsize=(7.4, 6.2))
    th = np.linspace(0, 2 * np.pi, 400)
    ax.plot(np.cos(th), np.sin(th), color="#555", lw=2, label="reference circle, $R=1$ m")
    ax.plot(np.cos(th) - 0.2, np.sin(th) - 0.2, color="#d6336c", lw=1.6, ls="--", label="after the jump (period 3): centre $(-0.2,-0.2)$ m")
    S = np.array([-1.5, 0.0])
    ax.add_patch(Polygon([S + [-0.12, -0.1], S + [-0.12, 0.1], S + [0.14, 0.0]], closed=True, fc="#2e86de", ec="k", zorder=5))
    ax.annotate("", xy=(-1.0, 0), xytext=(-1.5, 0), arrowprops=dict(arrowstyle="<->", color="k"))
    ax.text(-1.25, -0.16, "0.5 m", ha="center", fontsize=11)
    ax.plot([-1.0], [0], "o", color="#e03131", ms=9, zorder=6)
    ax.annotate("reference point at $t=0$", xy=(-1.0, 0.04), xytext=(-2.15, 1.25), fontsize=10, color="#e03131",
                arrowprops=dict(arrowstyle="->", color="#e03131"))
    ax.annotate("start pose: robot\nfaces the circle", xy=(-1.5, 0.08), xytext=(-2.15, 0.55), fontsize=10, arrowprops=dict(arrowstyle="->"))
    ax.annotate("", xy=(-1.0, -0.5), xytext=(-1.0, -0.04), arrowprops=dict(arrowstyle="-|>", color="#e03131", lw=2))
    ax.text(-1.08, -0.62, "reference moves\ncounter-clockwise", fontsize=9.5, color="#e03131", ha="right", va="top")
    ax.plot([0], [0], "+", color="k", ms=10); ax.text(0.04, 0.04, "centre", fontsize=9)
    ax.annotate("", xy=(-0.2, -0.2), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="#d6336c", lw=2))
    # look-ahead point (exaggerated inset)
    ins = ax.inset_axes([0.69, 0.05, 0.30, 0.26]); ins.axis("off")
    ins.set_xlim(-0.1, 1.2); ins.set_ylim(-0.4, 0.6)
    ins.add_patch(Polygon([[0.0, -0.18], [0.0, 0.18], [0.5, 0.0]], closed=True, fc="#2e86de", ec="k"))
    ins.plot([0.5, 1.0], [0, 0], color="k"); ins.plot([1.0], [0], "o", color="#e03131", ms=8)
    ins.text(0.25, -0.35, "axle centre $(x,y)$", ha="center", fontsize=8.5); ins.text(1.0, 0.1, "control point\n$P$, offset $d$", ha="center", fontsize=8.5)
    ins.set_title("look-ahead point (schematic)", fontsize=9)
    ax.set_xlim(-2.2, 3.4); ax.set_ylim(-1.6, 1.6); ax.set_aspect("equal")
    ax.set_xlabel("x [m] (relative to the circle centre, along the start heading)"); ax.set_ylabel("y [m]")
    ax.set_title("Geometry of the experiment", fontsize=13, fontweight="bold")
    ax.legend(loc="upper right", fontsize=9, framealpha=0.95)
    fig.savefig(os.path.join(FIG, "fig02_geometry.png"), dpi=170, bbox_inches="tight"); plt.close(fig)


# ------------------------------------------------------------------------------------------- fig03
def fig_timeline():
    T = 125.7; tp = T / 3
    fig, ax = plt.subplots(figsize=(12, 3.6))
    ax.set_xlim(0, T); ax.set_ylim(-0.7, 3); ax.grid(False)
    cols = ["#d3f0dc", "#ffe8c7", "#ffd6d6"]
    names = ["period 1: nominal", "period 2: +20 % model error", "period 3: circle centre jump"]
    for k in range(3):
        ax.add_patch(plt.Rectangle((k * tp, 1.2), tp, 0.9, fc=cols[k], ec="k"))
        ax.text(k * tp + tp / 2, 1.65, names[k], ha="center", va="center", fontsize=11, fontweight="bold")
    ax.text(0.5, 2.6, "t = 0 s: robot starts 0.5 m outside the circle\nand drives onto it (entry transient)", fontsize=10, va="center")
    ax.text(tp + 0.5, 0.05, "t = 41.9 s: the controller uses\n$\\tau_0=1.2\\,\\tau$ (model error injected\nin the feedback linearisation)", fontsize=10, va="center")
    ax.text(2 * tp + 0.5, 0.05, "t = 83.8 s: the reference centre is shifted\nby (-0.2, -0.2) m -> sudden 0.28 m error", fontsize=10, va="center")
    for t in (0, tp, 2 * tp, T):
        ax.plot([t, t], [1.1, 2.2], color="k", lw=1.2)
        ax.text(t, 1.02, f"{t:.1f} s", ha="center", va="top", fontsize=9.5)
    ax.text(T, 2.5, "nominal scenario = same schedule,\nno disturbance injected", ha="right", va="center", fontsize=10, color="#555")
    ax.axis("off")
    ax.set_title("Test schedule (one period = one lap = 41.9 s at 0.15 m/s on a 1 m circle)", fontsize=12, fontweight="bold", loc="left")
    fig.savefig(os.path.join(FIG, "fig03_scenario_timeline.png"), dpi=170, bbox_inches="tight"); plt.close(fig)


# ------------------------------------------------------------------------------------------- fig04
def fig_overlay(d):
    fig, axs = plt.subplots(2, 2, figsize=(11, 10.5), sharex=True, sharey=True)
    items = [("gz_nom_st", "gz_nom_ast", "Gazebo, nominal"), ("gz_pap_st", "gz_pap_ast", "Gazebo, paper scenario"),
             ("re_nom_st", "re_nom_ast", "Real robot, nominal"), ("re_pap_st", "re_pap_ast", "Real robot, paper scenario")]
    th = np.linspace(0, 2 * np.pi, 300)
    for ax, (a, b, title) in zip(axs.flat, items):
        ax.plot(np.cos(th), np.sin(th), color="#666", ls="--", lw=1.4, label="reference circle")
        if "pap" in a:
            ax.plot(np.cos(th) + np.mean(d[a][d[a].phase == 3].xrn), np.sin(th) + np.mean(d[a][d[a].phase == 3].yrn), color="#d6336c", ls=":", lw=1.3, label="circle after the jump")
        ax.plot(d[a].xn, d[a].yn, color=C_ST, lw=1.5, label="ST", alpha=0.9)
        ax.plot(d[b].xn, d[b].yn, color=C_AST, lw=1.5, label="AST", alpha=0.9)
        for k, c in ((a, C_ST), (b, C_AST)):
            ax.plot(d[k].xn.iloc[0], d[k].yn.iloc[0], "o", mfc="white", mec=c, ms=8, mew=2)
        ax.set_title(title, fontsize=12, fontweight="bold"); ax.set_aspect("equal"); ax.set_xlim(-1.8, 1.8); ax.set_ylim(-1.8, 1.8)
    for ax in axs[1]: ax.set_xlabel("x - x_centre [m]")
    for ax in axs[:, 0]: ax.set_ylabel("y - y_centre [m]")
    axs[0, 0].legend(loc="upper left", fontsize=9)
    fig.suptitle("Trajectories relative to the circle centre (open circles = start points, wheel odometry)", fontsize=13, fontweight="bold")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "fig04_trajectories_overlay.png"), dpi=150); plt.close(fig)


# ------------------------------------------------------------------------------------------- fig05
def fig_adaptation(d):
    fig, axs = plt.subplots(2, 2, figsize=(13, 7.5), sharex=True)
    for col, (key, title) in enumerate((("gz_pap_ast", "Gazebo simulation (AST, paper scenario)"), ("re_pap_ast", "Real TurtleBot3 (AST, paper scenario)"))):
        df = d[key]
        s = np.maximum(df.s1.abs(), df.s2.abs()).where(lambda v: v < 5)             # remove the +-125 rad/s glitch samples
        ax = axs[0, col]
        ax.semilogy(df.t, s.clip(lower=1e-4), color="#868e96", lw=0.6)
        ax.axhline(MU, color="#d6336c", lw=2, label="adaptation band $\\mu=0.02$")
        frac = float((s[df.t > 15] > MU).mean())
        ax.set_ylim(1e-4, 1.0); ax.set_title(title, fontsize=12, fontweight="bold")
        ax.text(0.99, 0.04, f"|s| above $\\mu$ for {100 * frac:.0f} % of the time (t > 15 s)", transform=ax.transAxes, ha="right", fontsize=10.5,
                bbox=dict(fc="white", ec="#ccc"))
        ax.set_ylabel("max(|s1|, |s2|)  [m/s]"); ax.legend(loc="upper right", fontsize=9)
        ax = axs[1, col]
        ax.plot(df.t, df.a1, color=C_AST, lw=1.4, label="$\\alpha_1$"); ax.plot(df.t, df.a2, color="#9c36b5", lw=1.0, label="$\\alpha_2$")
        ax.axhline(0.8, color=C_ST, ls="--", lw=1.4, label="ST fixed gain 0.8")
        ax.set_ylabel("adaptive gain $\\alpha$"); ax.set_xlabel("run time [s]"); ax.legend(loc="upper right", fontsize=9)
        ax.set_ylim(-0.05, 3.4)
        for t in (41.9, 83.8):
            axs[0, col].axvline(t, color="#aaa", ls=":"); ax.axvline(t, color="#aaa", ls=":")
    fig.suptitle("The adaptive gain only decays when the sliding variable stays inside the band mu", fontsize=13, fontweight="bold")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "fig05_adaptation_sim_vs_real.png"), dpi=150); plt.close(fig)


# ------------------------------------------------------------------------------------------- fig06
def fig_glitch(d):
    df = d["re_nom_st"]
    tg = df.t[df.w.abs() > 4].values
    t0 = tg[0]
    fig = plt.figure(figsize=(13, 7.2))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1])
    ax = fig.add_subplot(gs[0, :])
    ax.plot(df.t, df.w, color="#444", lw=0.6)
    ax.set_ylabel("measured $\\omega$ [rad/s]"); ax.set_xlabel("run time [s]")
    ax.set_title("Real TurtleBot3: measured angular velocity from /odom (nominal run, ST). One burst per lap.", fontsize=12, fontweight="bold")
    clusters = []
    for t in tg:
        if not clusters or t - clusters[-1] > 1.0: clusters.append(t)
    for t in clusters:
        ax.annotate(f"{t:.0f} s", xy=(t, 100), xytext=(t + 3, 105), fontsize=10, arrowprops=dict(arrowstyle="->"))
    ax.text(0.99, 0.08, "2$\\pi$ / 0.05 s = 125.7 rad/s: a yaw difference of one full turn\nover one odometry sample (heading wraps through $\\pm\\pi$)",
            transform=ax.transAxes, ha="right", fontsize=10.5, bbox=dict(fc="white", ec="#ccc"))
    ax = fig.add_subplot(gs[1, 0])
    z = df[(df.t > t0 - 0.4) & (df.t < t0 + 0.4)]
    ax.plot(z.t, z.w, "o-", color="#444", ms=3, lw=0.8); ax.set_xlabel("run time [s]"); ax.set_ylabel("measured $\\omega$ [rad/s]")
    ax.set_title(f"zoom around t = {t0:.1f} s (50 Hz log)", fontsize=11)
    ax = fig.add_subplot(gs[1, 1])
    q = df[(df.t > 50) & (df.t < 60)]
    ax.plot(q.t, q.v, color="#2e86de", lw=0.9, label="measured $v$ (odometry)")
    ax.plot(q.t, q.v_cmd, color="#aaa", lw=0.7, label="commanded $v$")
    ax.axhline(0.15, color="k", ls=":", lw=1, label="reference speed 0.15 m/s")
    sd = float(df[df.t > 20].v.std())
    ax.set_title(f"measured speed is noisy: std = {1000 * sd:.0f} mm/s after 20 s", fontsize=11)
    ax.set_xlabel("run time [s]"); ax.set_ylabel("v [m/s]"); ax.legend(fontsize=9, loc="upper right")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "fig06_odometry_glitch.png"), dpi=150); plt.close(fig)


# ------------------------------------------------------------------------------------------- fig07
def fig_summary():
    G = pd.read_csv(os.path.join(HERE, "output", "metrics_gazebo.csv"), index_col=0)
    R = pd.read_csv(os.path.join(HERE, "output", "metrics_real.csv"), index_col=0)
    fig, axs = plt.subplots(1, 3, figsize=(14, 4.6))
    labs = ["nominal", "paper"]
    def pair(df, col):
        return [[df.loc["nominal ST", col], df.loc["nominal AST", col]], [df.loc["paper ST", col], df.loc["paper AST", col]]]
    x = np.arange(4); w = 0.38
    for ax, col, title, unit in ((axs[0], "rms_p2_mm", "RMS error, period 2 (+20 % model error)", "mm"),
                                 (axs[1], "rms_p3_mm", "RMS error, period 3 (after the jump, excl. first 8 s)", "mm"),
                                 (axs[2], "chatter_dv", "command chatter (mean |dv_cmd|)", "m/s per sample")):
        vals_st = [G.loc["nominal ST", col], G.loc["paper ST", col], R.loc["nominal ST", col], R.loc["paper ST", col]]
        vals_ast = [G.loc["nominal AST", col], G.loc["paper AST", col], R.loc["nominal AST", col], R.loc["paper AST", col]]
        ax.bar(x - w / 2, vals_st, w, color=C_ST, label="ST"); ax.bar(x + w / 2, vals_ast, w, color=C_AST, label="AST")
        ax.set_xticks(x); ax.set_xticklabels(["Gazebo\nnominal", "Gazebo\npaper", "real\nnominal", "real\npaper"], fontsize=9.5)
        ax.set_yscale("log"); ax.set_ylabel(unit); ax.set_title(title, fontsize=11, fontweight="bold")
        for xi, v in zip(x - w / 2, vals_st): ax.text(xi, v * 1.08, f"{v:.3g}", ha="center", fontsize=8)
        for xi, v in zip(x + w / 2, vals_ast): ax.text(xi, v * 1.08, f"{v:.3g}", ha="center", fontsize=8)
    axs[0].legend()
    fig.suptitle("Simulation vs real robot (log scale): the chatter advantage of AST is large in simulation, small on the robot",
                 fontsize=12.5, fontweight="bold")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "fig07_summary_bars.png"), dpi=150); plt.close(fig)


def fig_comparisons():
    import subprocess, sys
    pr = os.path.join(HERE, "plot_results.py")
    jobs = [("fig10_gazebo_nominal.png", "Gazebo simulation: nominal scenario (ST vs AST)", ["gz_nom_st", "gz_nom_ast"], ["ST", "AST"], ""),
            ("fig11_gazebo_paper.png", "Gazebo simulation: paper scenario (ST vs AST)", ["gz_pap_st", "gz_pap_ast"], ["ST", "AST"], ""),
            ("fig12_real_nominal.png", "Real TurtleBot3: nominal scenario (ST vs AST)", ["re_nom_st", "re_nom_ast"], ["ST", "AST"], ""),
            ("fig13_real_paper.png", "Real TurtleBot3: paper scenario (ST vs AST)", ["re_pap_st", "re_pap_ast"], ["ST", "AST"], ""),
            ("fig14_real_leaf_blower.png", "Real TurtleBot3: AST with and without a leaf blower (orange bands: blower)", ["re_nom_ast", "re_blow"], ["AST, no disturbance", "AST + leaf blower"], "12-21;70-92")]
    for out, title, keys, labels, shade in jobs:
        cmd = [sys.executable, pr] + [os.path.join(ROOT, RUNS[k]) for k in keys] + ["--out", os.path.join(FIG, out), "--title", title]
        if shade:
            cmd += ["--shade", shade]
        subprocess.run(cmd + ["--labels", *labels], check=True)


if __name__ == "__main__":
    data = {k: load(v) for k, v in RUNS.items()}
    fig_block_diagram(); fig_geometry(); fig_timeline()
    fig_overlay(data); fig_adaptation(data); fig_glitch(data)
    if os.path.exists(os.path.join(HERE, "output", "metrics_real.csv")):
        fig_summary()
    fig_comparisons()
    print("figures written to", FIG)
