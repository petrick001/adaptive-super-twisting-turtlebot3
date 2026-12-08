# 2. Implementation

## 2.1 Software architecture

```
ros2_ws/src/ast_tracker/
├── ast_tracker/
│   ├── controller.py      pure Python (no ROS): Trajectory + SlidingController  <- the maths of docs/01_theory.md
│   ├── ast_tracker.py     ROS 2 node: odometry in, /cmd_vel out, safety logic, CSV log
│   └── identify_tau.py    step-response test that measures tau_v and tau_omega
├── run_real.sh            one experiment on the real robot (pre-flight checks, countdown, timestamped log)
├── plot_results.py        quick comparison plot (the repository's analysis/ has the full version)
├── package.xml, setup.py, setup.cfg
```

The control law lives in `controller.py` without any ROS dependency. It is therefore tested **offline**
(`tests/test_controller.py`) and the ROS node only does the plumbing:

```mermaid
flowchart LR
    subgraph robot["TurtleBot3 (real) or Gazebo"]
        odom["/odom<br/>pose, v, ω"]
        cmd["/cmd_vel<br/>(Twist or TwistStamped)"]
    end
    subgraph node["ast_tracker node (50 Hz)"]
        cb["odometry callback<br/>glitch rejection, optional low-pass"]
        traj["Trajectory<br/>P_r, dP_r, ddP_r"]
        ctl["SlidingController<br/>s, (A)ST, feedback linearisation"]
        guard["safety guards<br/>countdown, stale odometry,<br/>tracking loss, saturation"]
        log[("CSV log")]
    end
    odom --> cb --> ctl
    traj --> ctl --> guard --> cmd
    ctl --> log
```

### Topics

| topic | type | direction | note |
|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | in | pose and twist of the axle centre |
| `/cmd_vel` | `geometry_msgs/Twist` (ROS 2 Humble) or `TwistStamped` (Jazzy) | out | detected automatically from the robot's subscriber (`cmd_type:=auto`) |

### Log file (one row per control step, 50 Hz)

| column | meaning |
|---|---|
| `t` | run time [s], 0 at the end of the start countdown |
| `phase` | period 1, 2 or 3 |
| `x`, `y` | **control point** $P$ (not the axle centre), odometry frame [m] |
| `xr`, `yr` | reference point $P_r$ [m] |
| `s1`, `s2` | sliding variables [m/s] |
| `a1`, `a2` | gains $\alpha_1,\alpha_2$ (ST: constant 0.8) |
| `v_cmd`, `w_cmd` | commands sent to the robot [m/s, rad/s] |
| `v`, `w` | velocity fed back (odometry; filtered if `meas_tau>0`) |

The tracking error used everywhere in this repository is
$\lVert (x,y)-(x_r,y_r)\rVert$ from this file.

## 2.2 Parameters of the node

All parameters can be set with `--ros-args -p name:=value`.

| parameter | default | meaning |
|---|---|---|
| `mode` | `ast` | `st` or `ast` |
| `traj` | `circle` | `circle` (the paper) or `eight` (supervisor's figure-eight) |
| `scenario` | `paper` | `paper`: nominal, +20 % model error, centre jump; `plain` (nominal scenario): no disturbance |
| `cmd_type` | `auto` | `twist`, `stamped` or `auto` |
| `R`, `w_ref` | 1.0 m, 0.15 rad/s | circle radius and angular rate (speed 0.15 m/s) |
| `gap` | 0.5 m | the robot starts this far **outside** the circle |
| `A`, `b`, `offset` | 0.8, 0.4, 0.2 m | figure-eight dimensions and start offset |
| `jump_dx`, `jump_dy` | −0.2, −0.2 m | reference jump in period 3 (paper scenario) |
| `unc_scale` | 1.2 | model error factor in period 2 (paper scenario) |
| `d`, `lam` | 0.12 m, 1.0 | look-ahead distance, sliding-surface slope $\lambda$ |
| `tau_v`, `tau_w` | 0.08, 0.05 s | nominal velocity-loop time constants — **measure with `identify_tau`** |
| `st_alpha`, `st_beta` | 0.8, 0.1 | ST gains |
| `alpha0`, `vartheta`, `alpha_min`, `mu`, `kappa`, `eps` | 0.5, 0.25, 0.001, 0.02, 0.1, 0.2 | AST: initial gain, $\vartheta$, $\alpha_m$, $\mu$, $\kappa$, $\varepsilon$ |
| `z_max` | 3.0 | integrator clamp |
| `v_max`, `w_max` | 0.22 m/s, 2.0 rad/s | command saturation (TurtleBot3 Burger limits are 0.22 m/s and 2.84 rad/s) |
| `rate` | 50 Hz | control rate |
| `start_delay` | 5 s | the robot waits, stopped, before the run starts |
| `max_odom_age` | 0.5 s | stop if no odometry arrives for this long |
| `max_err` | 1.0 m | stop if the error stays above this for 1 s (after 5 s) |
| `w_glitch` | 4 rad/s | odometry angular velocities above this are ignored (heading-wrap glitch, see [real-robot analysis](05_real_robot_analysis.md)) |
| `meas_tau` | 0 s | optional low-pass on the measured velocities (0 = off) |
| `log_file` | `/tmp/ast_log.csv` | CSV output |

> **Which version produced the results?** The experiments reported in this repository (Gazebo on 2026-10-23 and the real
> robot on 2026-11-18) were run **before** `w_glitch` and `meas_tau` existed. To reproduce them exactly use
> `-p w_glitch:=1000 -p meas_tau:=0.0`. The control law itself is unchanged.

## 2.3 Safety logic (real robot)

| guard | behaviour |
|---|---|
| start countdown | the node publishes zero velocity for `start_delay` seconds; the reference is anchored to the pose at the end of the countdown |
| stale odometry | no `/odom` message for `max_odom_age` s → zero command, node exits |
| tracking loss | error > `max_err` for 1 s (after the first 5 s) → zero command, node exits |
| saturation | $\lvert v_r\rvert\le 0.22$ m/s, $\lvert\omega_r\rvert\le 2$ rad/s |
| Ctrl+C | zero command is published before exit |
| no subscriber | if nobody listens on `/cmd_vel` after 6 s the node refuses to start |

## 2.4 Identifying the velocity-loop time constants

```bash
ros2 run ast_tracker identify_tau            # real robot: moves ~0.3 m forward and turns ~85 deg
ros2 run ast_tracker identify_tau --ros-args -p use_sim_time:=true    # Gazebo
```

The script commands $v_r=0.1$ m/s for 3 s and $\omega_r=0.5$ rad/s for 3 s, reads the odometry twist, and reports the
time to reach 63.2 % of the final value as $\tau_v,\tau_\omega$. It warns if the robot barely moved (for example
because the command type is wrong), in which case the numbers are invalid.

## 2.5 Tests

`python -m pytest -q tests` runs six offline tests of `controller.py` against a simulated plant (first-order lags plus unicycle kinematics):

1. analytic reference derivatives equal finite differences (circle and figure-eight),
2. the circle starts 0.5 m ahead of the robot with the centre at $R+g=1.5$ m,
3. ST and AST converge onto the circle (RMS error < 10 / 5 / 5 mm in periods 1 / 2 / 3),
4. both tolerate the +20 % model error and the reference jump (AST within its band, < 30 mm),
5. AST produces more than three times less command chatter than ST,
6. the figure-eight is tracked (ST < 10 mm, AST < 25 mm).

These tests check the maths and the code, not the hardware.

## 2.6 One-lap scenarios and disturbances (December 2026)

Besides `plain` (3 laps) and `paper` (3 periods), the node has one-lap scenarios. In all of them the node stops by itself
one lap (`trail_laps` × period) after the robot has joined the circle (tracking error below `trail_join` = 5 cm).

| `scenario` | what happens | parameters (script default) |
|---|---|---|
| `jump` | the reference circle is shifted for a while, then returns to the original circle (one reference circle only) | `t_dist` 25 s, `jump_dx/jump_dy` −0.3 m, `jump_dur` 9 s |
| `model` | the controller's model is wrong for a while | `t_dist` 25 s, `unc_scale` 1.5, `model_dur` 12 s, `unc_mode` drift |
| `both` | model error first, then the jump | `t_model` 10 s, `t_dist` 28 s |
| `blower` | nothing is injected; the disturbance is physical (leaf blower) | none |

**How the model error is injected (`unc_mode`).** With `both` (the mode of the earlier runs) the time constants are scaled in the drift
term *and* in the input gain of the feedback linearisation. The two changes cancel: the loop only sees a gain `unc_scale` on the
virtual input, which the sliding mode removes completely (in simulation the error stays at 0.2 mm even at ×2), so the model error
was invisible. With `drift` the scaling is applied only to the drift term `Phi_0`, which is a real model mismatch acting as a
matched disturbance of the sliding variable; the tracking error and the adaptive gain then react visibly.
`controller.compute(..., tau_scale, drift_scale)` has both arguments.

The run scripts `run_jump.sh`, `run_model.sh`, `run_blower.sh` call `run_real.sh`; `MAX_ODOM_AGE` (default 0.5 s) sets how long odometry may be
missing before the safety stop. At start-up the node prints a `settings | build: ...` line with the values in use.
