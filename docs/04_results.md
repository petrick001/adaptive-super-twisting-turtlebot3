# 4. Results

All numbers are computed from the CSV logs by [`analysis/compute_metrics.py`](../analysis/compute_metrics.py)
(definitions in its docstring). The tracking error is the distance between the robot control point and the
reference point, **measured by the robot's own wheel odometry**. "RMS p1/p2/p3" is the RMS error in period 1/2/3;
the first 8 s of periods 1 and 3 (entry transient and reference jump) are excluded.
*Chatter* is the mean $\lvert v_{cmd}[k]-v_{cmd}[k-1]\rvert$ per 20 ms sample (smaller = smoother motor commands).

Every run has its own video with a live trajectory and a live error plot next to the footage
(playback speed ×12, ×10 for the blower run). The GIFs below are previews; the MP4 files in
[`media/videos/`](../media/videos/) are the full-quality versions.

---

## 4.1 Gazebo simulation

### Videos

**Nominal scenario** (no disturbance)

| Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|
| ![gazebo nominal ST](../media/gifs/gazebo_circle_nominal_ST.gif) | ![gazebo nominal AST](../media/gifs/gazebo_circle_nominal_AST.gif) |
| [MP4](../media/videos/gazebo_circle_nominal_ST.mp4) | [MP4](../media/videos/gazebo_circle_nominal_AST.mp4) |

**Paper scenario** (period 2: +20 % model error; period 3: the circle centre jumps by (−0.2, −0.2) m)

| Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|
| ![gazebo paper ST](../media/gifs/gazebo_circle_paper_ST.gif) | ![gazebo paper AST](../media/gifs/gazebo_circle_paper_AST.gif) |
| [MP4](../media/videos/gazebo_circle_paper_ST.mp4) | [MP4](../media/videos/gazebo_circle_paper_AST.mp4) |

In the paper-ST video the robot is hidden behind the terminal window of the screen recording for part of the run; the video
says so when it happens.

### Numbers

| run | RMS p1 [mm] | RMS p2 [mm] | RMS p3 [mm] | entry time [s] | jump peak [mm] | recovery [s] | chatter [m/s] |
|---|---|---|---|---|---|---|---|
| nominal ST | 2.4 | 2.5 | 2.3 | 3.7 | n/a | n/a | 0.0043 |
| nominal AST | 1.3 | 1.2 | 1.1 | 3.6 | n/a | n/a | 0.0002 |
| paper ST | 2.3 | 2.9 | 2.0 | 3.6 | 287 | 3.6 | 0.0038 |
| paper AST | 1.8 | 1.2 | **19.5** | 3.6 | 285 | n/a | 0.0003 |

| run | share of time with &#124;s&#124; > μ | mean α₁ (t > 15 s) | std of v_cmd [m/s] | max error after 15 s [mm] |
|---|---|---|---|---|
| nominal ST | 0.00 | 0.80 (fixed) | 0.004 | 5 |
| nominal AST | 0.00 | 0.00 | 0.000 | 3 |
| paper ST | 0.02 | 0.80 (fixed) | 0.011 | 287 |
| paper AST | 0.06 | 0.01 | 0.011 | 285 |

![gazebo nominal](../media/figures/fig10_gazebo_nominal.png)
![gazebo paper](../media/figures/fig11_gazebo_paper.png)

### What the simulation shows

1. **Both controllers track the circle from 0.5 m outside** and are on the track after about 3.6 s (entry time).
2. **AST reduces command chatter by a factor of about 27 (nominal) and 15 (paper)**, which is the main claim of the paper.
   The mean AST gain falls to almost zero (0.00–0.01) because the sliding variable stays inside the band $\mu$
   ([figure 5](#45-why-the-simulation-and-the-robot-differ)).
3. **The +20 % model error has no visible effect** on either controller (the RMS in period 2 is within 1 mm of period 1).
4. **After the centre jump (0.28 m error)** ST returns to about 2 mm within 3.6 s. AST also returns quickly, but then
   settles at **19.5 mm RMS**, which is the bound $\mu/\lambda=20$ mm predicted by equation (9) of the
   [theory](01_theory.md#61-what-the-adaptation-band-means-for-the-accuracy). With the paper's $\mu=0.02$ the AST is therefore
   *less accurate than the ST after a large disturbance*, in exchange for the smoother command.
5. In the nominal scenario AST is also more accurate (1.2 mm vs 2.5 mm), presumably because the ST's own chatter contributes to its error (not tested separately).

---

## 4.2 Real TurtleBot3

### Videos

**Nominal scenario**

| Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|
| ![real nominal ST](../media/gifs/real_circle_nominal_ST.gif) | ![real nominal AST](../media/gifs/real_circle_nominal_AST.gif) |
| [MP4](../media/videos/real_circle_nominal_ST.mp4) | [MP4](../media/videos/real_circle_nominal_AST.mp4) |

**Paper scenario**

| Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|
| ![real paper ST](../media/gifs/real_circle_paper_ST.gif) | ![real paper AST](../media/gifs/real_circle_paper_AST.gif) |
| [MP4](../media/videos/real_circle_paper_ST.mp4) | [MP4](../media/videos/real_circle_paper_AST.mp4) |

**One lap: centre jump and model error**

| | Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|---|
| Centre jump | ![real jump ST](../media/gifs/real_circle_jump_ST.gif) | ![real jump AST](../media/gifs/real_circle_jump_AST.gif) |
| | [MP4](../media/videos/real_circle_jump_ST.mp4) | [MP4](../media/videos/real_circle_jump_AST.mp4) |
| Model error | ![real model ST](../media/gifs/real_circle_model_ST.gif) | ![real model AST](../media/gifs/real_circle_model_AST.gif) |
| | [MP4](../media/videos/real_circle_model_ST.mp4) | [MP4](../media/videos/real_circle_model_AST.mp4) |

Recorded with the previous build of the node (December 2026, before the stronger disturbances): the circle centre is shifted by
(-0.2, -0.2) m = 0.28 m for 6 s, and the model error is injected with the original `unc_mode both` from t = 25 s to the end of the log
(the scale is not stored in the log; the script default of that build was ×1.2). The videos stop one lap after the robot has joined the
circle. Centre jump: error peaks at 278 mm (AST) / 274 mm (ST) when the circle jumps and at 271 / 266 mm when it returns; after the
return the error is below 30 mm again after 7.1 s (AST) / 4.3 s (ST). Model error: peak 64 mm (AST) / 24 mm (ST), i.e. small.
One run per condition.

**Pushed by a leaf blower** (one lap; orange bands = blower on the robot)

| Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|
| ![real blower ST](../media/gifs/real_circle_blower_ST.gif) | ![real blower AST](../media/gifs/real_circle_blower_AST.gif) |
| [MP4](../media/videos/real_circle_blower_ST.mp4) | [MP4](../media/videos/real_circle_blower_AST.mp4) |

One lap after the robot joins the circle, nothing injected by the software: the blower is held by hand and acts during the
orange bands of the error plot (read from the footage, about ±1 s). The two pushes are not identical, so this is a
demonstration and not a controlled comparison. Odometry error: ST peaks at 267 mm and is back below 30 mm after 26 s;
AST peaks at 78 mm and is back below 30 mm after 20 s.

### Numbers

| run | RMS p1 [mm] | RMS p2 [mm] | RMS p3 [mm] | entry time [s] | jump peak [mm] | recovery [s] | chatter [m/s] |
|---|---|---|---|---|---|---|---|
| nominal ST | 38.5 | 13.3 | 12.2 | 12.5 | n/a | n/a | 0.0133 |
| nominal AST | 30.5 | 12.9 | 11.5 | 13.2 | n/a | n/a | 0.0091 |
| paper ST | 74.0 | 16.2 | 18.5 | 14.5 | 273 | 4.8 | 0.0102 |
| paper AST | 28.2 | 17.3 | 20.2 | 12.7 | 277 | 4.4 | 0.0106 |
| nominal AST + leaf blower | 34.6 | 12.3 | 19.3 | 19.6* | n/a | n/a | 0.0097 |

\* the "entry time" of the blower run is set by the first blower push at about 19 s, not by the entry transient.

| run | share of time with &#124;s&#124; > μ | mean α₁ (t > 15 s) | std of v_cmd [m/s] | max error after 15 s [mm] | odometry glitches |
|---|---|---|---|---|---|
| nominal ST | 0.55 | 0.80 (fixed) | 0.022 | 49 | 3 |
| nominal AST | 0.69 | 1.36 | 0.021 | 70 | 3 |
| paper ST | 0.50 | 0.80 (fixed) | 0.019 | 273 | 3 |
| paper AST | 0.67 | 0.97 | 0.024 | 277 | 3 |
| nominal AST + leaf blower | 0.65 | 2.41 | 0.025 | 182 | 3 |

![real nominal](../media/figures/fig12_real_nominal.png)
![real paper](../media/figures/fig13_real_paper.png)

### What the real robot shows

1. **Both controllers track the circle with about 1–2 cm of odometry error** (RMS 12–17 mm in period 2) and keep
   doing so under the +20 % model error.
2. **The entry from outside the circle takes 12–15 s**, about four times longer than in simulation (3.6 s). The
   speed command is saturated at 0.22 m/s during the entry in both cases and the error shows an overshoot at about 10 s. A likely
   contributor is visible in the logs: between 0.5 s and 3 s the measured turn rate averages **−0.21 rad/s while the controller commands −0.45 rad/s**
   (10 runs); in Gazebo the two agree (−0.16 vs −0.15 rad/s). The robot therefore does not realise the commanded turn rate during the entry as quickly
   as the first-order model assumes ([section 5.5](05_real_robot_analysis.md#55-the-turn-rate-response-during-the-entry)). Why (acceleration
   limits, motor and driver behaviour, odometry) was not investigated.
3. **The centre jump** (error peak 0.27–0.28 m) is recovered within about 4–5 s by **both** controllers (4.8 s ST, 4.4 s AST).
   Unlike in simulation, the AST does not stay noticeably less accurate than the ST (RMS p3: 20.2 mm vs 18.5 mm).
4. **The chatter advantage of AST largely disappears**: 32 % lower in the nominal runs (0.0091 vs 0.0133), but no
   difference in the paper runs (0.0106 vs 0.0102). Compare the factor 15–27 in simulation.
5. **Three odometry glitches per run**, one per lap, are visible in every log ([analysis](05_real_robot_analysis.md)).
6. **Leaf blower.** The blower pushed the robot off the circle by up to 18 cm (error peak 182 mm at about 86 s)
   and the AST brought it back within about 5 s without any intervention (video above, last figure below).
   A smaller bump (57 mm) follows the first, shorter blower visit at about 19 s.

![leaf blower](../media/figures/fig14_real_leaf_blower.png)

---

## 4.3 How repeatable is a run?

Six complete nominal ST runs were logged on the real robot (same robot, same floor, one morning). They give the only
estimate of run-to-run variability in this study:

| quantity | mean ± std over 6 runs |
|---|---|
| RMS p2 | 14.2 ± 1.6 mm |
| RMS p3 | 14.0 ± 1.9 mm |
| entry time | 12.9 ± 2.6 s |
| chatter | 0.0130 ± 0.0005 m/s |

The complete table is in [`analysis/output/metrics_tables.md`](../analysis/output/metrics_tables.md).

How to read the comparisons with this in mind:

* RMS differences of 1–2 mm between ST and AST on the robot are **within the run-to-run spread** of ST (±1.6 mm) and cannot be attributed to the controller.
* The AST nominal chatter (0.0091) is far outside the ST spread (0.0130 ± 0.0005), so in the nominal scenario AST is genuinely smoother.
  But the single paper-scenario ST run (0.0102) is itself 21 % below the six nominal ST runs, so conditions
  changed between experiments by more than the repeat spread. With one AST run per condition, **differences below roughly 30 % between ST and AST should not be attributed to the controller.**
* The qualitative contrast between simulation (chatter reduced by 15–27×, mean gain ≈ 0) and the robot (chatter reduced by 0–32 %, mean gain 1–2.4) is far larger than any of these effects.

---

## 4.4 Trajectories

![overlay](../media/figures/fig04_trajectories_overlay.png)

Open circles are the start points, 0.5 m outside the circle (for ST and AST the start points differ because the runs
started where the previous run had ended). In the paper scenarios the dotted circle is the reference after the jump.
The simulated paths are smooth; the paths of the robot show small deviations from the circle that recur once per lap,
in time with the odometry glitches (t ≈ 34, 76 and 118 s, see [analysis](05_real_robot_analysis.md)).

---

## 4.5 Why the simulation and the robot differ

![adaptation](../media/figures/fig05_adaptation_sim_vs_real.png)

* **Left (Gazebo):** the sliding variable (top, log scale) stays below the band $\mu=0.02$ for 94 % of the time; the
  gain $\alpha_1$ (bottom) rises while the robot enters the circle, then decays to about zero. This is the behaviour the
  adaptive law is designed for, and it is why the command is so smooth.
* **Right (real robot):** the sliding variable is above the band for 67 % of the time. The measured velocity that
  enters $s$ is noisy and has a glitch once per lap ([analysis](05_real_robot_analysis.md)), so the adaptation keeps raising
  the gain, which wanders between 0 and 3 and never settles. The mechanism that gives the chatter reduction does not engage.

![summary](../media/figures/fig07_summary_bars.png)

## 4.6 Summary

| claim | simulation | real robot |
|---|---|---|
| tracks the circle from outside | yes, 3.6 s | yes, 12–15 s |
| robust to +20 % model error | yes | yes |
| recovers from the 0.28 m centre jump | ST 3.6 s; AST recovers but settles at 19.5 mm | ST 4.8 s, AST 4.4 s |
| AST has less chatter than ST | **yes, 15–27×** | nominal −32 %, paper no change (n = 1) |
| AST gain decays (no bounds needed) | yes (mean α ≈ 0) | no (mean α 1–2.4, \|s\| > μ for 67 % of the time) |
| recovers from a physical push | not tested | yes, AST, 18 cm in about 5 s (qualitative) |

**Conclusion.** In simulation the adaptive super-twisting controller reproduces the main result of the paper: robustness
equal to the super-twisting controller with a much smoother command. On the real robot, with the robot's own odometry as
feedback, both controllers are equally robust, but the smoothness advantage is mostly lost, because the sliding variable
is dominated by velocity-measurement noise. The adaptation band $\mu$ must be larger than the noise of $s$ for the
gain to decay, but the residual error is bounded by $\mu/\lambda$, so accuracy and smoothness have to be traded off
against the quality of the velocity measurement. (The paper's robot reported its state every 5 ms; in the TurtleBot3
logs the measured velocity changes in only about 40 % of the 50 Hz control steps, i.e. odometry arrives at roughly 20 Hz.)

**What this study does not show:** statistically significant differences between ST and AST on the robot (n = 1 per
condition), accuracy against an independent ground truth, the figure-eight on hardware, or any effect of the
measurement filter on the robot (it was only simulated, see [analysis](05_real_robot_analysis.md#53-a-possible-fix-simulated-not-tested-on-the-robot)).
