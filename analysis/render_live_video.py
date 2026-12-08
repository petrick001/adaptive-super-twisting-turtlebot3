#!/usr/bin/env python3
"""
render_live_video.py - render ONE run as a video with a live trajectory panel.

Layout (1920x1080)
    left, top     : footage of the run (Gazebo screen recording or phone video of the real robot)
    left, bottom  : tracking error vs. run time (log scale) with a moving cursor
    right, top    : live trajectory in the x-y plane: reference path (dashed), robot trail,
                    current robot position and current reference (target) point
    right, bottom : run information (controller, scenario, period, time, error)

Everything on the right/bottom is drawn from the CSV log written by the ast_tracker node,
so it is exactly the data of that run. The footage and the log are synchronised by two
numbers: the video time at which the run starts (--sync-start) and the video time at which
it ends (--sync-end).  For real-time footage sync-end = sync-start + run length (default).
For the Gazebo screen recordings the simulator ran slower than real time (real-time factor
about 0.72), so both numbers are given and the mapping is linear in between.

Example (real robot):
    python analysis/render_live_video.py \
        --log data/real/real_circle_paper_ast_full_094532.csv \
        --frames-dir /tmp/frames_6449 --frames-fps 2.4 --sync-start 5.8 \
        --controller AST --scenario paper --source "Real TurtleBot3" \
        --speed 12 --out media/videos/real_circle_paper_AST.mp4

The footage can be given either as a directory of frames (--frames-dir, sampled at
--frames-fps) or as a video file (--video, frames are then extracted with ffmpeg).
"""
import argparse
import glob
import math
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFilter, ImageFont

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

W, H = 1920, 1080
BG, CARD, EDGE = (15, 20, 27), (24, 31, 40), (52, 60, 72)
TXT, DIM = (232, 238, 244), (150, 160, 172)
COLORS = {"ST": (46, 134, 222), "AST": (240, 130, 30)}
CONTROLLER_NAMES = {"ST": "Super-Twisting (ST), fixed gains",
                    "AST": "Adaptive Super-Twisting (AST), adaptive gains"}
PERIOD_TEXT = {"paper": {1: "Period 1: nominal",
                         2: "Period 2: +20 % model error in the controller",
                         3: "Period 3: circle centre jumps by (-0.2, -0.2) m"},
               "nominal": {1: "Period 1: nominal", 2: "Period 2: nominal", 3: "Period 3: nominal"}}

ONE_LAP = ("jump", "model", "blower")      # one-lap scenarios (single disturbance, robot stops one lap after joining)
SCEN_TITLE = {"nominal": "nominal scenario", "paper": "paper scenario", "jump": "centre-jump disturbance",
              "model": "model-error disturbance", "blower": "leaf-blower disturbance"}
SCEN_BADGE = {"jump": "CENTRE JUMP", "model": "MODEL ERROR", "blower": "LEAF BLOWER"}

FOOT_BOX = (30, 92, 1100, 640)    # x, y, w, h  : footage panel
ERR_BOX = (30, 745, 1100, 320)    # error plot
XY_BOX = (1160, 92, 730, 730)     # trajectory plot
INFO_BOX = (1160, 835, 730, 230)  # information card


def font(size, bold=False):
    names = (["DejaVuSans-Bold.ttf"] if bold else []) + ["DejaVuSans.ttf"]
    dirs = ["/usr/share/fonts/truetype/dejavu/", ""]
    for d in dirs:
        for n in names:
            try:
                return ImageFont.truetype(d + n, size)
            except OSError:
                continue
    return ImageFont.load_default()


# --------------------------------------------------------------------------- data
def circle_fit(xs, ys):
    """Algebraic (Kasa) circle fit -> centre x, centre y, radius."""
    xs, ys = np.asarray(xs, float), np.asarray(ys, float)
    A = np.c_[2 * xs, 2 * ys, np.ones(len(xs))]
    c = np.linalg.lstsq(A, xs ** 2 + ys ** 2, rcond=None)[0]
    return c[0], c[1], math.sqrt(c[2] + c[0] ** 2 + c[1] ** 2)


def one_lap_end(df):
    """(join time, end time): run time when the error first drops below 5 cm, and one lap later."""
    j = float(df[df.err_mm < 50.0].t.min())
    o = df[df.phase != 2] if (df.phase == 3).any() else df
    ang = np.unwrap(np.arctan2(o.yrn.values, o.xrn.values))
    w = abs(np.polyfit(o.t.values, ang, 1)[0])            # rad/s of the reference point
    return j, j + 2 * math.pi / w


def load_log(path, scenario="paper"):
    df = pd.read_csv(path)
    df["err_mm"] = np.hypot(df.x - df.xr, df.y - df.yr) * 1000.0
    # 0.5 s running median (25 samples at 50 Hz) is what is displayed; the raw error is in the CSV
    df["err_s"] = df.err_mm.rolling(25, center=True, min_periods=1).median()
    if scenario in ONE_LAP:
        # one-lap runs: phase 1 is only part of a lap, so fit the circle to the original reference
        # (for the jump runs the shifted reference of phase 2 is left out)
        orig = df[df.phase != 2] if scenario == "jump" else df
        cx, cy, _ = circle_fit(orig.xr, orig.yr)
        c = pd.Series({"xr": cx, "yr": cy})
    else:
        c = df[df.phase == 1][["xr", "yr"]].mean()      # mean over one full lap = circle centre
    df["xn"], df["yn"] = df.x - c.xr, df.y - c.yr
    df["xrn"], df["yrn"] = df.xr - c.xr, df.yr - c.yr
    return df


def period_length(df):
    """Duration of one period (the log has three equal periods)."""
    return float(df.t.max()) / 3.0


# --------------------------------------------------------------------------- static plots
def fig_to_image(fig):
    fig.canvas.draw()
    return Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB")


def build_xy_background(df, size, lim, color):
    fig = plt.figure(figsize=(size / 100, size / 100), dpi=100)
    ax_rect = [0.115, 0.095, 0.855, 0.855]
    ax = fig.add_axes(ax_rect)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.grid(True, color="#d9dde3", lw=0.8)
    ax.set_xlabel("x - x_centre [m]", fontsize=11)
    ax.set_ylabel("y - y_centre [m]", fontsize=11)
    ax.tick_params(labelsize=10)
    if "circle_R" in df.attrs:                                  # one-lap scenarios: the one reference circle
        a = np.linspace(0, 2 * math.pi, 361)
        ax.plot(df.attrs["circle_R"] * np.cos(a), df.attrs["circle_R"] * np.sin(a), ls="--", lw=1.6, color="#6b7480", zorder=2)
    else:
        ref = df[df.phase <= 2]
        ax.plot(ref.xrn, ref.yrn, ls="--", lw=1.6, color="#6b7480", zorder=2)
    ax.set_title("trajectory from wheel odometry (control point)", fontsize=11)
    handles = [Line2D([0], [0], color="#6b7480", ls="--", lw=1.6, label="reference path"),
               Line2D([0], [0], marker="o", color="w", markerfacecolor="#e03131", markersize=8, label="reference point now"),
               Line2D([0], [0], color=tuple(c / 255 for c in color), lw=2.5, label="robot trail")]
    ax.legend(handles=handles, loc="upper left", fontsize=9, framealpha=0.9)
    img = fig_to_image(fig)
    plt.close(fig)
    left = ax_rect[0] * size
    top = (1 - ax_rect[1] - ax_rect[3]) * size
    side = ax_rect[2] * size

    def to_px(x, y):
        return left + (np.asarray(x) + lim) / (2 * lim) * side, top + (lim - np.asarray(y)) / (2 * lim) * side
    return img, to_px


def build_err_background(df, w, h, windows, scenario, t_end, ymin=0.3, ymax=900.0, accent=(0.18, 0.53, 0.87)):
    fig = plt.figure(figsize=(w / 100, h / 100), dpi=100)
    rect = [0.075, 0.21, 0.905, 0.67]
    ax = fig.add_axes(rect)
    ax.set_yscale("log")
    ax.set_xlim(0, t_end)
    ax.set_ylim(ymin, ymax)
    ax.grid(True, which="major", color="#d9dde3", lw=0.8)
    ax.grid(True, which="minor", color="#eef0f3", lw=0.5)
    ax.set_xlabel("run time [s]", fontsize=11)
    ax.set_ylabel("tracking error [mm]", fontsize=11)
    ax.tick_params(labelsize=10)
    ax.plot(df.t, df.err_s.clip(lower=ymin), color="#c5cbd3", lw=1.0)       # whole run, faint
    if scenario not in ONE_LAP:
        tp = period_length(df)
        for k in (1, 2):
            ax.axvline(k * tp, color="#8a93a0", ls=":", lw=1.2)
        short = {"paper": {1: "period 1: nominal", 2: "period 2: +20 % model error", 3: "period 3: centre jump"},
                 "nominal": {1: "period 1", 2: "period 2", 3: "period 3"}}[scenario]
        for k in (1, 2, 3):
            ax.text((k - 0.5) * tp, ymax * 0.55, short[k], ha="center", va="top", fontsize=9.5, color="#4a5260")
    for (a, b, label) in windows:
        ax.axvspan(a, b, color="#f0a030", alpha=0.28, lw=0)
        ax.text((a + b) / 2, ymin * 1.4, label, ha="center", va="bottom", fontsize=9, color="#a35a00")
    img = fig_to_image(fig)
    plt.close(fig)
    left, top = rect[0] * w, (1 - rect[1] - rect[3]) * h
    wid, hei = rect[2] * w, rect[3] * h
    l0, l1 = math.log(ymin), math.log(ymax)

    def to_px(t, e):
        e = np.clip(np.asarray(e, dtype=float), ymin, ymax)
        return left + np.asarray(t) / t_end * wid, top + (l1 - np.log(e)) / (l1 - l0) * hei
    return img, to_px


# --------------------------------------------------------------------------- footage
class Footage:
    def __init__(self, frames_dir, fps, blur_top=0.0, box=FOOT_BOX):
        self.files = sorted(glob.glob(os.path.join(frames_dir, "*.jpg")) + glob.glob(os.path.join(frames_dir, "*.png")))
        if not self.files:
            sys.exit(f"no frames found in {frames_dir}")
        self.fps, self.blur_top, self.box = fps, blur_top, box
        self._cache = (None, None)

    def get(self, v):
        i = int(min(max(round(v * self.fps), 0), len(self.files) - 1))
        if self._cache[0] == i:
            return self._cache[1]
        im = Image.open(self.files[i]).convert("RGB")
        _, _, bw, bh = self.box
        s = min(bw / im.width, bh / im.height)
        im = im.resize((max(1, int(im.width * s)), max(1, int(im.height * s))), Image.LANCZOS)
        if self.blur_top > 0:                          # privacy: blur the top band of the frame
            band = im.crop((0, 0, im.width, int(im.height * self.blur_top))).filter(ImageFilter.GaussianBlur(30))
            im.paste(band, (0, 0))
        panel = Image.new("RGB", (bw, bh), (0, 0, 0))
        panel.paste(im, ((bw - im.width) // 2, (bh - im.height) // 2))
        self._cache = (i, panel)
        return panel


def extract_frames(video, fps, out_dir, crop=None, size="1100:640"):
    vf = f"fps={fps}"
    if crop:
        vf += f",crop={crop}"
    vf += f",scale={size}:force_original_aspect_ratio=decrease"
    os.makedirs(out_dir, exist_ok=True)
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", video, "-vf", vf, "-q:v", "3",
                    os.path.join(out_dir, "f_%05d.jpg")], check=True)


# --------------------------------------------------------------------------- drawing helpers
def dotted_circle(draw, cx, cy, r, px, color, width=3, step_deg=6):
    for a in range(0, 360, step_deg * 2):
        pts = [(math.cos(math.radians(a + d)) * r + cx, math.sin(math.radians(a + d)) * r + cy) for d in range(0, step_deg + 1, 2)]
        xs, ys = px([p[0] for p in pts], [p[1] for p in pts])
        draw.line(list(zip(xs * 2, ys * 2)), fill=color, width=width)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log", required=True, help="CSV log written by ast_tracker")
    ap.add_argument("--frames-dir", help="directory with footage frames (jpg/png), sampled at --frames-fps")
    ap.add_argument("--video", help="footage video (frames are extracted with ffmpeg)")
    ap.add_argument("--crop", help="ffmpeg crop for --video, e.g. 2040:1186:132:915")
    ap.add_argument("--frames-fps", type=float, default=2.4)
    ap.add_argument("--sync-start", type=float, required=True, help="video time [s] at which the run starts (t = 0 in the log)")
    ap.add_argument("--sync-end", type=float, help="video time [s] at which the run ends (default: sync-start + log length)")
    ap.add_argument("--controller", choices=["ST", "AST"], required=True)
    ap.add_argument("--scenario", choices=["nominal", "paper", "jump", "model", "blower"], required=True)
    ap.add_argument("--source", default="Real TurtleBot3", help="label, e.g. 'Gazebo simulation'")
    ap.add_argument("--note", default="", help="extra line below the title")
    ap.add_argument("--windows", default="", help="annotated run-time windows 'a-b:label;a-b:label' (e.g. disturbance)")
    ap.add_argument("--speed", type=float, default=12.0, help="playback speed relative to run time")
    ap.add_argument("--fps", type=int, default=24)
    ap.add_argument("--t-start", type=float, default=0.0, help="first run time to render [s]")
    ap.add_argument("--t-end", type=float, help="last run time to render [s]")
    ap.add_argument("--hidden", default="", help="video-time intervals 'a-b;c-d' in which the robot is hidden in the footage")
    ap.add_argument("--blur-top", type=float, default=0.0, help="blur this fraction of the footage height from the top")
    ap.add_argument("--one-lap", action="store_true",
                    help="render only until one lap after the robot has joined the circle (always on for jump/model/blower)")
    ap.add_argument("--max-frames", type=int, default=0, help="debug: stop after N frames")
    ap.add_argument("--out", required=True)
    ap.add_argument("--gif", help="also write a small GIF preview")
    args = ap.parse_args()

    df = load_log(args.log, args.scenario)
    T = float(df.t.max())                      # length of the log (maps run time to footage time)
    S = args.sync_start
    E = args.sync_end if args.sync_end else S + T
    one_lap = args.scenario in ONE_LAP
    if args.t_end:
        t_end = args.t_end
    elif one_lap or args.one_lap:
        t_join, t_end = one_lap_end(df)
        t_end = min(t_end, T)
        print(f"  joined the circle at {t_join:.1f} s, one lap ends at {t_end:.1f} s")
    else:
        t_end = T
    T_disp = t_end                             # what the plots and the information card show
    if one_lap:
        o = df[df.phase != 2] if args.scenario == "jump" else df
        df.attrs["circle_R"] = circle_fit(o.xrn, o.yrn)[2]
    color = COLORS[args.controller]

    tmp = None
    frames_dir = args.frames_dir
    if not frames_dir:
        if not args.video:
            sys.exit("give --frames-dir or --video")
        tmp = tempfile.mkdtemp(prefix="frames_")
        extract_frames(args.video, args.frames_fps, tmp, args.crop)
        frames_dir = tmp
    footage = Footage(frames_dir, args.frames_fps, args.blur_top)

    windows = []
    for item in filter(None, args.windows.split(";")):
        rng, label = item.split(":", 1)
        a, b = rng.split("-")
        windows.append((float(a), float(b), label))
    shift = None                               # (dx, dy, t_a, t_b) of the centre jump (relative to the original centre)
    if args.scenario in ("jump", "model") and (df.phase == 2).any():
        p2 = df[df.phase == 2]
        ta, tb = float(p2.t.min()), float(p2.t.max())
        if args.scenario == "jump":
            c2 = circle_fit(p2.xrn, p2.yrn)
            shift = (c2[0], c2[1], ta, tb)
        if not windows:
            windows.append((ta, min(tb, t_end), SCEN_BADGE[args.scenario]))

    dv = df[df.t <= t_end]
    lim = max(1.7, math.ceil((max(dv.xn.abs().max(), dv.yn.abs().max(), dv.xrn.abs().max(), dv.yrn.abs().max()) + 0.12) * 10) / 10)
    xy_bg, xy_px = build_xy_background(df, XY_BOX[2], lim, color)
    lo = float(np.percentile(df[(df.t > 10) & (df.t <= t_end)].err_s, 1))
    ymin = max(0.01, 10 ** math.floor(math.log10(max(lo, 0.011))))        # lower edge: a decade below the typical error
    err_bg, err_px = build_err_background(df, ERR_BOX[2], ERR_BOX[3], windows, args.scenario, T_disp, ymin=ymin)

    # static canvas ----------------------------------------------------------------------
    canvas = Image.new("RGB", (W, H), BG)
    d0 = ImageDraw.Draw(canvas)
    d0.text((30, 14), f"{args.source}: circle tracking, {SCEN_TITLE[args.scenario]}",
            font=font(36, True), fill=TXT)
    d0.text((30, 58), CONTROLLER_NAMES[args.controller] + (f"   |   {args.note}" if args.note else ""), font=font(22), fill=color)
    d0.rounded_rectangle((1690, 26, 1890, 72), 12, fill=CARD, outline=EDGE)
    tw = d0.textlength(f"speed x{args.speed:g}", font=font(24, True))
    d0.text((1790 - tw / 2, 33), f"speed x{args.speed:g}", font=font(24, True), fill=TXT)
    for (x, y, w, h) in (FOOT_BOX, ERR_BOX, XY_BOX):
        d0.rectangle((x - 2, y - 2, x + w + 1, y + h + 1), outline=EDGE, width=2)
    d0.rounded_rectangle((INFO_BOX[0], INFO_BOX[1], INFO_BOX[0] + INFO_BOX[2], INFO_BOX[1] + INFO_BOX[3]), 14, fill=CARD, outline=EDGE)

    # reference geometry for the jump circle ----------------------------------------------------
    ref1 = df[df.phase == 1]
    R = float(np.hypot(ref1.xrn, ref1.yrn).mean())
    if one_lap:
        jump, has_jump, t_jump = (0.0, 0.0), False, 1e9
    else:
        ph3 = df[df.phase == 3][["xrn", "yrn"]].mean()
        jump = (float(ph3.xrn), float(ph3.yrn))
        has_jump = math.hypot(*jump) > 0.05
        t_jump = 2 * period_length(df)
    sub = df.iloc[::5]                                   # 10 Hz for drawing
    ts = df.t.values

    hidden = []
    for item in filter(None, args.hidden.split(";")):
        a, b = item.split("-")
        hidden.append((float(a) - 0.4, float(b) + 0.4))

    pad = int(1.0 * args.fps)
    n_main = int(math.ceil((t_end - args.t_start) / args.speed * args.fps))
    total = n_main + pad
    if args.max_frames:
        total = min(total, args.max_frames)

    cmd = ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(args.fps),
           "-i", "-", "-c:v", "libx264", "-preset", "fast", "-crf", "24", "-pix_fmt", "yuv420p",
           "-movflags", "+faststart", args.out]
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    enc = subprocess.Popen(cmd, stdin=subprocess.PIPE)

    for k in range(total):
        t = min(args.t_start + k * args.speed / args.fps, t_end)
        v = S + t * (E - S) / T
        im = canvas.copy()
        d = ImageDraw.Draw(im)

        # footage
        im.paste(footage.get(v), FOOT_BOX[:2])
        for (a, b, label) in windows:
            if a <= t <= b:
                d.rounded_rectangle((FOOT_BOX[0] + 14, FOOT_BOX[1] + 14, FOOT_BOX[0] + 14 + d.textlength(label, font=font(28, True)) + 28,
                                     FOOT_BOX[1] + 62), 10, fill=(240, 160, 48))
                d.text((FOOT_BOX[0] + 28, FOOT_BOX[1] + 20), label, font=font(28, True), fill=(20, 20, 20))

        if any(a <= v <= b for (a, b) in hidden):
            msg = "robot hidden behind the terminal window (original recording)"
            mw = d.textlength(msg, font=font(20, True))
            d.rounded_rectangle((FOOT_BOX[0] + 14, FOOT_BOX[1] + FOOT_BOX[3] - 54, FOOT_BOX[0] + 14 + mw + 24, FOOT_BOX[1] + FOOT_BOX[3] - 14), 8, fill=(30, 30, 30))
            d.text((FOOT_BOX[0] + 26, FOOT_BOX[1] + FOOT_BOX[3] - 47), msg, font=font(20, True), fill=(255, 220, 120))

        # live trajectory (supersampled overlay)
        size = XY_BOX[2]
        xy = xy_bg.copy()
        ov = Image.new("RGBA", (size * 2, size * 2), (0, 0, 0, 0))
        od = ImageDraw.Draw(ov)
        if has_jump and t >= t_jump:
            dotted_circle(od, jump[0], jump[1], R, xy_px, (224, 49, 49, 200), width=3)
        elif shift and shift[2] <= t <= shift[3]:                      # the shifted reference circle, while it lasts
            dotted_circle(od, shift[0], shift[1], R, xy_px, (224, 49, 49, 200), width=3)
        s = sub[sub.t <= t]
        if len(s) > 1:
            px_, py_ = xy_px(s.xn.values, s.yn.values)
            od.line(list(zip(px_ * 2, py_ * 2)), fill=color + (255,), width=6, joint="curve")
        rx, ry = np.interp(t, ts, df.xn.values), np.interp(t, ts, df.yn.values)
        gx, gy = np.interp(t, ts, df.xrn.values), np.interp(t, ts, df.yrn.values)
        (pr_x, pg_x), (pr_y, pg_y) = xy_px([rx, gx], [ry, gy])
        sx, sy = xy_px(df.xn.iloc[0], df.yn.iloc[0])
        od.ellipse((sx * 2 - 12, sy * 2 - 12, sx * 2 + 12, sy * 2 + 12), outline=(40, 40, 40, 255), width=4)
        od.line([(pr_x * 2, pr_y * 2), (pg_x * 2, pg_y * 2)], fill=(224, 49, 49, 255), width=3)
        od.ellipse((pg_x * 2 - 14, pg_y * 2 - 14, pg_x * 2 + 14, pg_y * 2 + 14), fill=(224, 49, 49, 255))
        od.ellipse((pr_x * 2 - 17, pr_y * 2 - 17, pr_x * 2 + 17, pr_y * 2 + 17), fill=color + (255,), outline=(255, 255, 255, 255), width=4)
        ov = ov.resize((size, size), Image.LANCZOS)
        xy.paste(ov, (0, 0), ov)
        ImageDraw.Draw(xy).text((int(sx) + 12, int(sy) - 26), "start", font=font(15, True), fill=(40, 40, 40))
        im.paste(xy, XY_BOX[:2])

        # live error plot
        ew, eh = ERR_BOX[2], ERR_BOX[3]
        eimg = err_bg.copy()
        eov = Image.new("RGBA", (ew * 2, eh * 2), (0, 0, 0, 0))
        eo = ImageDraw.Draw(eov)
        se = sub[sub.t <= t]
        if len(se) > 1:
            ex, ey = err_px(se.t.values, se.err_s.values)
            eo.line(list(zip(ex * 2, ey * 2)), fill=color + (255,), width=5, joint="curve")
        e_now = float(np.interp(t, ts, df.err_s.values))
        cx, cy = err_px(t, e_now)
        top_y = err_px(t, 900.0)[1]
        bot_y = err_px(t, ymin)[1]
        eo.line([(cx * 2, top_y * 2), (cx * 2, bot_y * 2)], fill=(40, 40, 40, 255), width=3)
        eo.ellipse((cx * 2 - 10, cy * 2 - 10, cx * 2 + 10, cy * 2 + 10), fill=color + (255,), outline=(255, 255, 255, 255), width=3)
        eov = eov.resize((ew, eh), Image.LANCZOS)
        eimg.paste(eov, (0, 0), eov)
        im.paste(eimg, ERR_BOX[:2])

        # info card
        phase = int(df.phase.values[min(np.searchsorted(ts, t), len(ts) - 1)])
        x0, y0 = INFO_BOX[0] + 24, INFO_BOX[1] + 16
        d.text((x0, y0), CONTROLLER_NAMES[args.controller], font=font(24, True), fill=color)
        if one_lap:
            in_win = any(a <= t <= b for (a, b, _) in windows)
            if args.scenario == "jump":
                status = {1: "Nominal tracking", 2: f"DISTURBANCE: circle centre shifted by ({shift[0]:+.2f}, {shift[1]:+.2f}) m",
                          3: "Disturbance over: back on the original circle"}[phase] if shift else "Nominal tracking"
            elif args.scenario == "model":
                status = {1: "Nominal tracking", 2: "DISTURBANCE: model error in the controller",
                          3: "Disturbance over"}[phase]
            else:
                status = "DISTURBANCE: leaf blower pushes the robot" if in_win else "Nominal tracking"
        else:
            status = PERIOD_TEXT[args.scenario][phase]
        d.text((x0, y0 + 40), status, font=font(23), fill=(255, 190, 90) if status.startswith("DISTURBANCE") else TXT)
        d.text((x0, y0 + 80), f"run time  {t:6.1f} s  /  {T_disp:.1f} s", font=font(26, True), fill=TXT)
        d.text((x0, y0 + 120), (f"tracking error  {e_now:6.2f} mm" if e_now < 10 else f"tracking error  {e_now:6.1f} mm"), font=font(26, True), fill=TXT)
        d.text((x0, y0 + 168), "error = distance between robot control point and reference point (wheel odometry),",
               font=font(15), fill=DIM)
        d.text((x0, y0 + 188), "shown as a 0.5 s running median", font=font(15), fill=DIM)

        enc.stdin.write(im.tobytes())
        if k % 60 == 0:
            print(f"  frame {k}/{total}", flush=True)

    enc.stdin.close()
    enc.wait()
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)
    if args.gif:
        vf = ("fps=10,scale=800:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=96[p];"
              "[s1][p]paletteuse=dither=bayer:bayer_scale=4")
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", args.out, "-vf", vf, "-loop", "0", args.gif], check=True)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
