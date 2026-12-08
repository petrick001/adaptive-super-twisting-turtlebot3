# 3. Experimental protocol

## 3.1 Overview

| | Gazebo simulation | Real TurtleBot3 |
|---|---|---|
| date | 2026-10-23 | 2026-11-18 |
| robot | TurtleBot3 Burger (simulated) | TurtleBot3 Burger |
| ROS 2 / simulator | Jazzy, Gazebo (`gz sim`) via `turtlebot3_gazebo` | Humble on the control PC, robot connected over WiFi |
| localisation | simulated wheel odometry (`/odom`) | wheel odometry (`/odom`) |
| ground truth | simulator pose is equal to the odometry here | none (see limitations); overhead phone video is qualitative |
| reference | circle, $R=1$ m, 0.15 m/s, robot starts 0.5 m outside | the same |
| controllers | ST, AST | ST, AST |
| scenarios | nominal, paper | nominal, paper, plus nominal + leaf blower (AST only) |
| runs used | 4 (one per condition) | 5 reported (see below) + 8 further logs |
| run length | 125.7 s of simulated time (about 173 s of wall-clock time, real-time factor 0.72) | 125.7 s |

*Naming.* In the code and in the file names the nominal scenario is called `plain` (`-p scenario:=plain`);
in the text it is called "nominal scenario". "Paper scenario" is `-p scenario:=paper`.

## 3.2 Parameters

| parameter | value | note |
|---|---|---|
| look-ahead distance $d$ | 0.12 m | |
| sliding slope $\lambda$ | 1.0 | |
| $\tau_v,\ \tau_\omega$, Gazebo | 0.08 s, 0.05 s | `identify_tau` returned 0.08 s and 0.02 s; 0.02 s equals the odometry sample period (20 ms), so 0.05 s was used for $\tau_\omega$ |
| $\tau_v,\ \tau_\omega$, real robot | **not recorded** (script default 0.08 s / 0.05 s unless `TAU_V`, `TAU_W` were exported) | the values passed to the controller are not stored in the logs. A regression on the logs ([section 5.5](05_real_robot_analysis.md#55-the-turn-rate-response-during-the-entry)) shows that the real velocity response is much slower than a 0.05 s lag, at least for the turn rate |
| ST gains | $\alpha=0.8,\ \beta=0.1$ | paper |
| AST | $\vartheta=0.25,\ \alpha_m=0.001,\ \mu=0.02,\ \kappa=0.1,\ \varepsilon=0.2$, $\alpha(0)=0.5$ | paper (except $\alpha(0)$) |
| saturation | 0.22 m/s, 2 rad/s | |
| loop rate | 50 Hz | |

## 3.3 Procedure

### Gazebo (as recorded in the screen capture)

```bash
ros2 launch turtlebot3_gazebo empty_world.launch.py            # terminal 1
ros2 run ast_tracker identify_tau --ros-args -p use_sim_time:=true   # once, gives tau_v, tau_w
TAU="-p tau_v:=0.08 -p tau_w:=0.05"
mkdir -p ~/results && cd ~/results
for sc in plain paper; do for m in st ast; do
  ros2 run ast_tracker ast_tracker --ros-args -p use_sim_time:=true $TAU \
    -p traj:=circle -p scenario:=$sc -p mode:=$m -p log_file:=$PWD/circle_${sc}_${m}.csv
done; done
```

The four runs follow each other without resetting the world, so each run starts where the previous one ended. This
is why the circles of different runs are at different places in the odometry frame; every plot in this repository is
therefore drawn **relative to the circle centre**, which is recovered from the log (mean of the reference over period 1).

### Real robot

```bash
# robot: ros2 launch turtlebot3_bringup robot.launch.py          (ROS_DOMAIN_ID=30)
# PC:    ros2 run ast_tracker identify_tau                         -> export TAU_V=... TAU_W=...
cd ~/turtlebot3_ws/src/ast_tracker
./run_real.sh st plain        # nominal scenario, ST
./run_real.sh ast plain
./run_real.sh st paper        # paper scenario, ST
./run_real.sh ast paper
```

For every run the robot was placed on the floor facing open space (no marks were made on the floor), the phone
recording was started, Enter was pressed, and after the 5 s countdown the run started. The circle is generated
relative to the robot's pose at that moment.

### Leaf-blower run

The run `real_circle_plain_ast_full_100539` is an AST run in the nominal scenario during which a person pushed the
robot with a handheld leaf blower, standing close to it and aiming the nozzle at it: first for a few seconds
(run time about 12–21 s) and again for about 20 s (about 70–92 s). The force of the blower was neither measured nor
controlled, the distance varied, and no ST run with the blower was recorded.
This is a qualitative demonstration of recovery from a physical disturbance, not a controlled experiment.

## 3.4 Which logs are used

| figure / video | log file |
|---|---|
| Gazebo nominal ST / AST | `data/gazebo/circle_plain_st.csv`, `circle_plain_ast.csv` |
| Gazebo paper ST / AST | `data/gazebo/circle_paper_st.csv`, `circle_paper_ast.csv` |
| real nominal ST | `data/real/real_circle_plain_st_full_093524.csv` (the last of six complete ST nominal runs) |
| real nominal AST | `data/real/real_circle_plain_ast_full_093926.csv` |
| real paper ST / AST | `data/real/real_circle_paper_st_full_094231.csv`, `..._paper_ast_full_094532.csv` |
| real blower | `data/real/real_circle_plain_ast_full_100539.csv` |

The other real logs (two short dry runs at reduced speed, six earlier ST nominal runs of which five are complete)
are kept in `data/real/`; the complete ST runs are used to estimate the run-to-run variability
([results](04_results.md#43-how-repeatable-is-a-run)). See [`data/README.md`](../data/README.md).

## 3.5 Synchronising footage and logs

The live trajectory next to each video is drawn from the log, so the footage and the log have to be aligned in time.
The robot starts moving when the node starts the run and stops when it finishes, so these two instants were found
by **tracking the robot in the footage** and reading off when it starts and stops moving.

| run | video | run start in the video [s] | run end in the video [s] | method |
|---|---|---|---|---|
| Gazebo nominal ST | screen capture | 26.0 | 200.0 | motion onset; stop before the next run |
| Gazebo nominal AST | | 201.0 | 371.7 | the ≈1 s pause between consecutive runs |
| Gazebo paper ST | | 372.4 | 545.0 | |
| Gazebo paper AST | | 546.3 | 719.4 | stop of the robot |
| real nominal ST | `IMG_6446` | 5.5 | start + 125.7 | motion onset − 0.3 s (the robot accelerates before it is visibly moving) |
| real nominal AST | `IMG_6447` | 6.3 | start + 125.7 | |
| real paper ST | `IMG_6448` | 6.2 | start + 125.7 | |
| real paper AST | `IMG_6449` | 5.8 | start + 125.7 | |
| real blower | `IMG_6450` | −4.0 | | the video started 4 s into the run; fitted by matching the two blower visits in the video with the two error bumps in the log |

* The Gazebo wall-clock durations found this way (174.0, 170.7, 172.6 and 173.1 s for 125.7 s of simulated time)
  are consistent with each other (real-time factor about 0.72), and the first one agrees with the 173.5 s between the
  "started" and "finished" lines that the node printed in the terminal. The mapping between video time and run time is
  taken as linear, i.e. a constant real-time factor within a run.
* Accuracy: about ±0.5 s for the real runs and the Gazebo runs; about ±1.5 s for the blower run.
* In the Gazebo recording the terminal window covers part of the Gazebo view, so in the paper-ST video the robot is hidden
  behind it for about 17 % of the run (the video says so when it happens).
* The person holding the blower in the blower video is the author.

### One-lap runs (December 2026)

The one-lap videos (`real_circle_blower_ST`, `real_circle_blower_AST`) are rendered up to one lap after the robot has joined
the circle (error below 5 cm), which is when the node stops. The phone was held by hand and the recordings start after the run
had begun, so the start of the footage in run time was found from the instant at which the robot stops at the end of the lap
(AST: video starts 1.3 s into the run; ST: 7.0 s) and checked against the first visible effect of the blower on the logged
error. The orange blower bands were read from the footage (when the nozzle is at the robot). Accuracy: about ±0.5 s for the
start, about ±1 s for the bands.

The centre-jump and model-error videos were filmed with a static phone camera. There the path of the robot in the footage was fitted
to the logged odometry (a plane homography, 1–4 px residual) while searching the start offset: the run starts at 3.9 s (jump AST,
`IMG_1739`), 1.6 s (jump ST, `IMG_1741`), 1.5 s (model ST, `IMG_1742`) and 1.4 s (model AST, `IMG_1743`) of the footage, accuracy about ±0.2 s.

## 3.6 Limitations of the protocol

* **One run per condition** for the main comparisons (n = 1). The only estimate of run-to-run variability is the six complete ST nominal runs on the real robot.
* **Error is measured by the robot's own odometry**, so slip or odometry drift is invisible in it. The overhead phone video was not calibrated, so it was not used for a quantitative ground truth.
* Gazebo ran slower than real time (≈0.72) and the four runs followed each other without resetting.
* The +20 % "model error" is injected in the controller's model, not in the robot (as in the paper); the robot itself is unchanged.
* The leaf-blower disturbance is neither calibrated nor repeated and was applied to AST only.
