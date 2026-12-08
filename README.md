# Adaptive Super-Twisting Sliding-Mode Trajectory Tracking on a TurtleBot3

**Gazebo simulation and real-robot study of the controller of Matraji et al. (2018), adapted from a skid-steered Pioneer 3AT to a differential-drive TurtleBot3 Burger (ROS 2).**

[![license: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E)
![python](https://img.shields.io/badge/python-3.10%2B-3776AB)

Author: Theodore Petrick Reimmer & Muhammad Waqas Ahsan — Master's programme VIBOT, Université Bourgogne Europe (course project, 2026).

> **In one sentence.** In simulation the adaptive super-twisting controller (AST) tracks a circle as accurately as the
> plain super-twisting controller (ST) with **15–27× less command chatter**; on the real robot both controllers track
> within about 1–2 cm and recover from a 0.28 m reference jump and from a leaf-blower push, but the chatter advantage
> mostly disappears, because the robot's noisy odometry velocity keeps the adaptive gain high. The repository documents the
> maths, the experiments, the evidence for this explanation and the limits of what was measured.

## Contents

1. [Abstract](#abstract)
2. [Videos: every run, ST and AST side by side](#videos-every-run-st-and-ast-side-by-side)
3. [Method in one page](#method-in-one-page)
4. [Experiments](#experiments)
5. [Results](#results)
6. [Limitations](#limitations)
7. [Repository layout](#repository-layout)
8. [Quick start](#quick-start)
9. [Future work](#future-work)
10. [References, acknowledgements, licence](#references)

## Abstract

Sliding-mode controllers are robust to parametric uncertainty and disturbances, but their discontinuous action causes
chattering. Second-order sliding modes such as the super-twisting algorithm (ST) move the discontinuity into the derivative of the control
and give a continuous command, but their gains must be tuned from bounds on the uncertainty that are rarely known.
Matraji et al. [[1]](#references) combine the adaptive super-twisting algorithm of Shtessel et al. [[3]] - #references - with feedback
linearisation to track a circle with a skid-steered robot, and report that the adaptive gains remove the need for
bounds and reduce chattering.

We re-implement this controller for a TurtleBot3 Burger in ROS 2 (a look-ahead point replaces the skid-steering
geometry; the velocity loops are modelled by first-order lags) and test it on **the paper's three-period scenario**
(nominal / +20 % model error / sudden 0.28 m shift of the circle) in Gazebo and on the real robot, starting **outside** the circle.
Each run is documented by a video with a live trajectory and error plot next to the footage.
The simulation reproduces the paper's main finding. On the robot, the odometry velocity has 22 % noise and a
once-per-lap heading-wrap glitch; the sliding variable is then above the adaptation band 50–69 % of the time and the gain does not decay.
We quantify this, show a simulated remedy, and state what was not measured.

## Videos: every run, ST and AST side by side

Each GIF is a preview of a full-quality MP4 (links below each pair). Left: footage. Right: live trajectory relative to the circle centre
(orange/blue trail = robot, red dot = reference point). Bottom: live tracking error, log scale. Speed ×12.

### Gazebo simulation, paper scenario (+20 % model error, then circle-centre jump)

| Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|
| ![](media/gifs/gazebo_circle_paper_ST.gif) | ![](media/gifs/gazebo_circle_paper_AST.gif) |
| [MP4](media/videos/gazebo_circle_paper_ST.mp4) | [MP4](media/videos/gazebo_circle_paper_AST.mp4) |

### Real TurtleBot3, paper scenario

| Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|
| ![](media/gifs/real_circle_paper_ST.gif) | ![](media/gifs/real_circle_paper_AST.gif) |
| [MP4](media/videos/real_circle_paper_ST.mp4) | [MP4](media/videos/real_circle_paper_AST.mp4) |

### Nominal scenario (no disturbance)

| | Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|---|
| Gazebo | ![](media/gifs/gazebo_circle_nominal_ST.gif) | ![](media/gifs/gazebo_circle_nominal_AST.gif) |
| | [MP4](media/videos/gazebo_circle_nominal_ST.mp4) | [MP4](media/videos/gazebo_circle_nominal_AST.mp4) |
| Real robot | ![](media/gifs/real_circle_nominal_ST.gif) | ![](media/gifs/real_circle_nominal_AST.gif) |
| | [MP4](media/videos/real_circle_nominal_ST.mp4) | [MP4](media/videos/real_circle_nominal_AST.mp4) |

### Real TurtleBot3, one lap: centre jump and model error

| | Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|---|
| Centre jump | ![](media/gifs/real_circle_jump_ST.gif) | ![](media/gifs/real_circle_jump_AST.gif) |
| | [MP4](media/videos/real_circle_jump_ST.mp4) | [MP4](media/videos/real_circle_jump_AST.mp4) |
| Model error | ![](media/gifs/real_circle_model_ST.gif) | ![](media/gifs/real_circle_model_AST.gif) |
| | [MP4](media/videos/real_circle_model_ST.mp4) | [MP4](media/videos/real_circle_model_AST.mp4) |

Recorded with the previous build of the node (December 2026, before the stronger disturbances): the circle centre is shifted by
(-0.2, -0.2) m = 0.28 m for 6 s, and the model error is injected with the original `unc_mode both` from t = 25 s to the end of the log
(the scale is not stored in the log; the script default of that build was ×1.2). The videos stop one lap after the robot has joined the
circle. Centre jump: error peaks at 278 mm (AST) / 274 mm (ST) when the circle jumps and at 271 / 266 mm when it returns; after the
return the error is below 30 mm again after 7.1 s (AST) / 4.3 s (ST). Model error: peak 64 mm (AST) / 24 mm (ST), i.e. small.
One run per condition.

### Real robot pushed by a leaf blower (one lap, ST and AST)

| Super-Twisting (ST) | Adaptive Super-Twisting (AST) |
|---|---|
| ![](media/gifs/real_circle_blower_ST.gif) | ![](media/gifs/real_circle_blower_AST.gif) |
| [MP4](media/videos/real_circle_blower_ST.mp4) | [MP4](media/videos/real_circle_blower_AST.mp4) |

One lap after the robot joins the circle, nothing injected by the software: the blower is held by hand and acts during the
orange bands of the error plot (read from the footage, about ±1 s). The two pushes are not identical, so this is a
demonstration and not a controlled comparison. Odometry error: ST peaks at 267 mm and is back below 30 mm after 26 s;
AST peaks at 78 mm and is back below 30 mm after 20 s.

### Real robot pushed by a leaf blower (AST, nominal scenario, earlier run)

![](media/gifs/real_circle_nominal_AST_leafblower.gif)

[MP4](media/videos/real_circle_nominal_AST_leafblower.mp4) — the blower acts during the orange bands of the error plot;
the robot is off the circle by up to 18 cm and is back on it within about 5 s.

## Method in one page

Full derivation: [`docs/01_theory.md`](docs/01_theory.md).

The controlled output is a **look-ahead point** $P$ at distance $d=0.12$ m in front of the wheel axle, whose velocity is
$\dot P=B(\theta)\,[v\ \omega]^\top$ with $\det B=d$. The velocity loops are modelled as first-order lags with time constants $\tau_v,\tau_\omega$.
With the tracking error $e=P-P_r$ the sliding variable is

$$
s=\lambda\,e+\dot e ,\qquad \dot s=\Phi+G\,u,\qquad u=(v_r,\omega_r)\ \text{(commands)} .
$$

**Feedback linearisation** with nominal parameters, $u=G_0^{-1}(w-\Phi_0)$, gives $\dot s=w+\text{(bounded matched uncertainty)}$.
The virtual input $w$ comes from the **super-twisting** algorithm

$$
w_i=-\alpha_i\,\lvert s_i\rvert^{1/2}\mathrm{sign}(s_i)+z_i,\qquad \dot z_i=-\beta_i\mathrm{sign}(s_i),
$$

with constant gains ($\alpha=0.8,\ \beta=0.1$) for ST, and with the **adaptive gains** of the AST:

$$
\dot\alpha=\begin{cases}\vartheta\mathrm{sign}(\lvert s\rvert-\mu),&\alpha>\alpha_m\\ \kappa,&\alpha\le\alpha_m\end{cases},\qquad \beta=\varepsilon\alpha .
$$

The gain grows while $\lvert s\rvert>\mu$ and decays inside the band, so no bound on the uncertainty is needed.
A consequence derived in the theory document: since $\dot e=-\lambda e+s$, a sliding variable kept inside the band leaves a residual error up to $\mu/\lambda=20$ mm.

![architecture](media/figures/fig01_block_diagram.png)

## Experiments

Details and exact commands: [`docs/03_experimental_protocol.md`](docs/03_experimental_protocol.md).

![geometry](media/figures/fig02_geometry.png)

* **Reference:** circle of radius 1 m at 0.15 m/s (period 41.9 s). The robot starts **0.5 m outside** the circle, facing it, and has to drive onto the track.
* **Run:** three periods, 125.7 s. *Paper scenario:* period 1 nominal; period 2 the controller's model uses $\tau_0=1.2\tau$ (+20 % model error);
  period 3 the reference centre jumps by (−0.2, −0.2) m. *Nominal scenario:* no disturbance.
* **Platforms:** Gazebo (ROS 2 Jazzy, `turtlebot3_gazebo`) and a real TurtleBot3 Burger (ROS 2 Humble, WiFi), 50 Hz loop.
* **Measure:** distance between control point and reference point from the robot's wheel odometry; command chatter $=\overline{\lvert\Delta v_{cmd}\rvert}$.
* **Runs:** one per condition (n = 1), plus six repeats of the nominal ST run on the robot as variability estimate.

![schedule](media/figures/fig03_scenario_timeline.png)

## Results

Full tables, figures and discussion: [`docs/04_results.md`](docs/04_results.md) and [`docs/05_real_robot_analysis.md`](docs/05_real_robot_analysis.md).

| | Gazebo | Real TurtleBot3 |
|---|---|---|
| tracks the circle from 0.5 m outside | yes, 3.6 s | yes, 12–15 s |
| error during +20 % model error (RMS, period 2) | ST 2.9 mm, AST 1.2 mm | ST 16.2 mm, AST 17.3 mm |
| 0.28 m reference jump | ST recovers in 3.6 s; **AST settles at 19.5 mm** (≈ μ/λ = 20 mm) | ST 4.8 s, AST 4.4 s |
| command chatter, AST vs ST (nominal / paper) | **27× / 15× smaller** | 32 % smaller / no difference |
| adaptive gain (mean α, t > 15 s) | ≈ 0 (decays, as designed) | 1.0 – 2.4 (never decays) |
| share of time with $\lvert s\rvert>\mu$ | 0 – 6 % | 50 – 69 % |
| physical push (leaf blower) | not tested | AST: error peak 18 cm, back on track in ≈ 5 s |

![summary](media/figures/fig07_summary_bars.png)

**Why the robot differs from the simulation.** The measured speed on the robot has a standard deviation of 0.033 m/s on a 0.15 m/s reference (22 %; 3 % in Gazebo) and the odometry
reports ±125 rad/s once per lap when the heading wraps through ±π. The noise of $s$ (0.027–0.036 m/s) exceeds the band $\mu=0.02$, so the adaptation keeps increasing the gain:

![adaptation](media/figures/fig05_adaptation_sim_vs_real.png)

A simulation with matching synthetic noise shows that a velocity low-pass makes ST smoother (chatter 0.0060 → 0.0020) while AST does not profit,
unless its band is narrowed — and then it only reaches the ST's performance ([analysis](docs/05_real_robot_analysis.md#53-a-possible-fix-simulated-not-tested-on-the-robot)). This fix is **not validated on the robot**.

## Limitations

* **n = 1 per condition.** The only variability estimate is six repeats of the nominal ST run on the robot (RMS 14.2 ± 1.6 mm, chatter 0.0130 ± 0.0005); differences between ST and AST smaller than about 30 % should not be attributed to the controller.
* **The error is the robot's own odometry**, which cannot see slip. The overhead phone videos were recorded but not calibrated, so there is no independent ground truth (the paper used an overhead camera with image processing).
* The leaf-blower disturbance was neither calibrated nor repeated, and was applied to AST only.
* Gazebo ran at ≈ 0.72× real time; the four Gazebo runs were not reset between runs; in the Gazebo screen recording the terminal window hides the robot part of the time in one video.
* The first-order velocity model is crude on the real robot: in the first seconds the measured turn rate is only about half of the commanded one (−0.21 vs −0.45 rad/s; Gazebo: equal), a likely contributor to the entry transient being four times slower than in simulation. This was not tested further ([analysis](docs/05_real_robot_analysis.md#55-the-turn-rate-response-during-the-entry)).
* The real-robot logs were recorded **before** the odometry-glitch rejection was added, so they contain the glitch. The tests of the fix are simulated.
* The time constants $\tau_v,\tau_\omega$ passed to the controller on the robot were not stored in the logs (script default 0.08 s / 0.05 s unless exported; [protocol](docs/03_experimental_protocol.md#32-parameters)).

## Repository layout

```
.
├── README.md                    this file
├── docs/
│   ├── 01_theory.md             full derivation (model, sliding variables, feedback linearisation, ST, AST, bound μ/λ)
│   ├── 02_implementation.md     architecture, ROS 2 topics, parameters, safety logic, tests
│   ├── 03_experimental_protocol.md   platforms, procedure, which logs are used, footage synchronisation, limitations
│   ├── 04_results.md            tables, figures, videos, discussion
│   ├── 05_real_robot_analysis.md     odometry glitch, noise, why the gain does not decay, simulated fix
│   └── 06_reproduce.md          all commands
├── ros2_ws/src/ast_tracker/     ROS 2 package: controller.py (pure Python), node, identify_tau, run_real.sh
├── tests/test_controller.py     offline tests of the control law
├── data/{gazebo,real}/          all CSV logs + data/README.md
├── analysis/                    metrics, figures, plots, video renderer, noise simulation, tau check, video build script
└── media/{videos,gifs,figures}/ nine per-run videos (MP4), GIF previews, diagrams and plots
```

## Quick start

```bash
git clone https://github.com/petrick001/adaptive-super-twisting-turtlebot3.git && cd adaptive-super-twisting-turtlebot3
python3 -m venv .venv && source .venv/bin/activate && pip install -r requirements.txt
python -m pytest -q tests                  # control-law tests, no robot needed
python analysis/compute_metrics.py         # all numbers of the results
python analysis/make_figures.py            # all figures
```

Running the controller on Gazebo or a TurtleBot3: [`docs/06_reproduce.md`](docs/06_reproduce.md).

## Future work

1. **Independent ground truth.** Calibrate the overhead phone videos (homography from known floor points, as in the paper's image-processing validation) and compare with the odometry error.
2. **Test the odometry fix on the robot** (glitch rejection and velocity low-pass, `-p meas_tau:=0.1`), with at least five runs per condition and a statistical comparison of ST and AST.
3. **A better velocity estimate** (observer or filtered pose differentiation) so that the noise of $s$ drops below $\mu$; then test whether AST regains its chatter advantage.
4. **Tune $\mu$** to the accuracy that is needed (residual error up to $\mu/\lambda$).
5. **Controlled disturbance** (calibrated push, ST and AST both) and the **figure-eight** of the supervisor's plan on the robot (implemented and unit-tested, not run).
6. Understand the slower entry transient of the real robot: re-measure $\tau_\omega$ with `identify_tau`, run with a larger $\tau_\omega$, and check the turn-rate response.

## References

1. I. Matraji, A. Al-Durra, A. Haryono, K. Al-Wahedi, M. Abou-Khousa, *Trajectory tracking control of Skid-Steered Mobile Robot based on adaptive Second Order Sliding Mode Control*, Control Engineering Practice 72 (2018) 167–176, doi:[10.1016/j.conengprac.2017.11.009](https://doi.org/10.1016/j.conengprac.2017.11.009). The paper is not redistributed in this repository.
2. A. Levant, *Sliding order and sliding accuracy in sliding mode control*, Int. J. Control 58(6) (1993) 1247–1263.
3. Y. Shtessel, M. Taleb, F. Plestan, *A novel adaptive-gain supertwisting sliding mode controller: Methodology and application*, Automatica 48(5) (2012) 759–769.

**Acknowledgements.** Thanks to the supervising professor for the trajectory specification and for asking for a live trajectory next to every video.

**Citation.** See [`CITATION.cff`](CITATION.cff). **Licence.** MIT ([`LICENSE`](LICENSE)); the licence covers the code and the original figures and videos of this repository, not the cited papers.
