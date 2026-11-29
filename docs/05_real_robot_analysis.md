# 5. Real-robot analysis: why the adaptive gain does not decay

The real robot behaves differently from the simulation in one important respect: the adaptive gain never settles
([figure 5 of the results](04_results.md#45-why-the-simulation-and-the-robot-differ)). The logs contain two problems of
the robot's odometry that explain this. This document documents them, quantifies them, and describes a software fix
that was **simulated but not tested on the robot**.

## 5.1 A heading-wrap glitch once per lap

![glitch](../media/figures/fig06_odometry_glitch.png)

*Top:* the measured angular velocity $\omega$ from `/odom` in the real nominal ST run. Every lap the log contains a short burst
of values of about ±125 rad/s, three times per run, at $t\approx 34$, 76 and 118 s (spacing 41.9 s = one lap).
The robot cannot turn faster than 2.84 rad/s, and the commanded $\omega$ never exceeded 2 rad/s, so these values are not real motion.
*Bottom left:* a zoom at $t=33.9$ s: single samples at about ±125 rad/s and 0 elsewhere.

**Explanation (hypothesis consistent with the data).** $2\pi/0.05\,\text{s}=125.7$ rad/s: the robot's odometry
twist seems to be computed as a finite difference of the yaw angle, and when the heading wraps through $\pm\pi$ a
jump of one full turn ($2\pi$) in one odometry period (50 ms) produces ±125.7 rad/s. The bursts happen at the lap period because
the robot heading crosses ±π once per lap on a circle. We did not inspect the robot's odometry code.

**Effect.** The glitch enters $\dot P=B\eta$ through $d\,\omega$ (about 15 m/s with $d=0.12$ m, hugely larger than any real
velocity), so $s$ jumps to about ±13, the command saturates ($\omega_{cmd}=\pm2$ rad/s) for a few samples, and the
tracking error shows a small bump (5–7 cm) at each glitch. The log records the glitch in the columns `w`, `s1`, `s2` and `w_cmd`.

## 5.2 Noisy velocity feedback

*Bottom right of the figure above:* the measured linear velocity in a steady stretch of the same run. The reference speed is 0.15 m/s.

| | Gazebo | real robot |
|---|---|---|
| fraction of 50 Hz control steps in which the measured velocity changes | 83 % (≈ 42 Hz odometry) | 40 % (≈ 20 Hz odometry) |
| std of the measured $v$ (nominal ST, t > 20 s) | 0.004 m/s (3 %) | 0.033 m/s (22 %) |
| std of the sliding variable $s_1$ (nominal ST, t > 20 s) | 0.005 m/s | 0.027 m/s |
| share of time with $\lvert s\rvert>\mu=0.02$ | 0–6 % | 50–69 % |
| mean AST gain $\alpha_1$ (t > 15 s) | 0.00 – 0.01 | 0.97 – 2.41 |

The sliding variable contains the measured velocity, $s=\lambda e+B\eta-\dot P_r$. With the velocity noise above, the noise of $s$ (0.027–0.036 m/s) is
larger than the AST band $\mu=0.02$ m/s. In the AST law (8) of the [theory](01_theory.md#6-adaptive-super-twisting-ast),
$\lvert s\rvert>\mu$ **increases** the gain, so the gain wanders between roughly 0 and 3 and never decays. The mechanism that
makes the command smooth in simulation (gain ≈ 0 inside the band) never engages, and the AST command is as noisy as the ST command.

This noise also reaches the command directly: after the feedback linearisation (5) the command contains the measured velocity with a gain of order one, so
the noise of the measurement appears as chatter of $v_{cmd}$ **independent of the controller**. This explains why the chatter of ST and AST on
the robot is similar (0.009–0.013 m/s per sample), and an order of magnitude above AST in simulation (0.0002–0.0003).

## 5.3 A possible fix (simulated, not tested on the robot)

Two software changes were implemented in `ast_tracker` after the experiments:

* **Glitch rejection** (`w_glitch`, default 4 rad/s): an odometry twist with $\lvert\omega\rvert>4$ rad/s is discarded and the previous value is kept.
* **Measurement low-pass** (`meas_tau`, default 0 = off): first-order filter on the measured $v$ and $\omega$ before they enter the controller.

[`analysis/simulate_noise_fix.py`](../analysis/simulate_noise_fix.py) tests them on a *simulated* robot whose odometry has synthetic noise and glitch
of the size seen in the logs (20 Hz updates, 0.035 m/s and 0.06 rad/s white noise, ±125.6 rad/s at every heading wrap; plant lag 0.12 s;
controller model 0.10 s / 0.09 s; mean of 3 seeds):

| case | controller | RMS error [mm] | max error [mm] | chatter [m/s] | share &#124;s&#124; > μ | mean α |
|---|---|---|---|---|---|---|
| A. as logged: noise + glitch | ST | 9.2 | 33 | 0.0060 | 0.60 | 0.80 |
| | AST | 19.2 | 76 | 0.0068 | 0.72 | 0.56 |
| B. + glitch rejection | ST | 8.4 | 28 | 0.0060 | 0.59 | 0.80 |
| | AST | 16.4 | 54 | 0.0068 | 0.72 | 0.57 |
| C. + low-pass 0.1 s | ST | 6.5 | 26 | **0.0020** | 0.30 | 0.80 |
| | AST (μ = 0.02) | 23.1 | 87 | 0.0029 | 0.71 | 0.38 |
| | AST (μ = 0.01) | 9.6 | 31 | 0.0023 | 0.74 | 0.74 |

What this simulation says (it does **not** prove that the robot would behave the same way):

* Case A reproduces the qualitative behaviour of the real logs: both controllers are noisy, AST has no chatter advantage, and $\lvert s\rvert>\mu$ for most of the time. (It exaggerates the AST's RMS error: on the robot ST and AST had similar RMS errors, here AST is twice as large. The synthetic noise is only matched in size, not in structure.)
* Glitch rejection alone removes the saturation bursts and reduces the largest errors (AST 76 → 54 mm) but not the chatter.
* The low-pass cuts ST chatter by a factor of three. AST does not profit from it: the noise still exceeds the band, so its gain stays high.
* With a narrower band ($\mu=0.01$) and the low-pass the AST reaches about the same error and chatter as ST, not better.

**Practical consequence.** On hardware with this odometry quality the plain super-twisting controller with a measurement filter is the better choice;
the adaptive version needs a velocity estimate whose noise is clearly below $\mu$ to show its advantage. Verifying this on the robot is
future work (see [README](../README.md#future-work)).

## 5.4 What this analysis does and does not establish

* **Established by the logs:** the glitch (bursts of ±125 rad/s, one per lap, in every one of the 13 real logs: three per 126 s run, one run shows four), the velocity noise of 22 % of the reference speed, the sliding variable above the band for 50–69 % of the time, the AST gain that never decays.
* **Hypothesis:** the heading-wrap origin of the glitch, and that the noise comes from the odometry's finite-difference velocity at about 20 Hz.
* **Simulation only:** the effect of the two fixes.

## 5.5 The turn-rate response during the entry

The controller assumes first-order velocity loops with short time constants ($\tau_v=0.08$ s, $\tau_\omega=0.05$ s by default).
[`analysis/estimate_tau_from_logs.py`](../analysis/estimate_tau_from_logs.py) checks this assumption from the logs alone: over the entry transient
(0–3 s for $v$, 0–6 s for $\omega$) the change of the measured velocity over 0.3 s windows is regressed on the mean of
(command − measured velocity); the slope is $1/\tau$.

| | Gazebo (4 runs) | real robot (10 complete runs) |
|---|---|---|
| $\tau_v$ from the regression | 0.06 – 0.09 s (median 0.08; identify_tau gave 0.08) | 0.2 – 0.5 s (median 0.39) |
| quality of the fit for $v$ (median $R^2$) | 1.00 | 0.23 |
| $\tau_\omega$ from the regression | 0.03 – 0.04 s | not identifiable ($R^2<0.12$, values 1 – 18 s) |
| mean commanded turn rate, t = 0.5 – 3 s | −0.15 rad/s | **−0.45 rad/s** |
| mean measured turn rate, t = 0.5 – 3 s | −0.16 rad/s | **−0.21 rad/s** |

* The method is validated by Gazebo: it recovers the time constants that were measured there with the step test, with $R^2\ge 0.98$.
* On the real robot the first-order model fits poorly. In the first seconds the measured turn rate reaches only about half of the commanded value, while
  in the steady state on the circle command and measurement agree (0.15 rad/s). So the *steady* gain is one, but the *transient* response is much slower or limited.
* The controller computes its command from the model: it adds the acceleration it needs multiplied by the assumed short time constant to the measured velocity.
  If the robot is slower than assumed, the effect of the command is smaller than expected, the error stays large, and the command stays large (saturated at 0.22 m/s for the speed).
  This is a plausible reason for the slow entry (12–15 s instead of 3.6 s); it was **not** tested, for example by running with a larger $\tau_\omega$.
* **Caveats:** the regression uses noisy odometry velocities and a model that does not fit, so the real-robot numbers are indicative only.
  The values of $\tau_v,\tau_\omega$ that were passed to the controller during the real runs are not recorded
  (script default 0.08 s / 0.05 s unless they were exported); a new `identify_tau` run on the robot would give a direct measurement.
