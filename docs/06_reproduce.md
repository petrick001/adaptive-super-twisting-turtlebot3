# 6. Reproducing everything

## 6.1 Analysis only (no robot, no ROS needed)

```bash
git clone https://github.com/petrick001/adaptive-super-twisting-turtlebot3.git
cd adaptive-super-twisting-turtlebot3
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

python -m pytest -q tests                 # offline tests of the control law (6 tests)
python analysis/compute_metrics.py        # -> analysis/output/metrics_*.csv and metrics_tables.md
python analysis/make_figures.py           # -> media/figures/fig01 ... fig14
python analysis/simulate_noise_fix.py     # -> analysis/output/noise_fix.csv (synthetic-noise simulation)
python analysis/estimate_tau_from_logs.py # -> analysis/output/tau_from_logs.csv (velocity-loop lag check)
```

All tables in [`docs/04_results.md`](04_results.md) and [`docs/05_real_robot_analysis.md`](05_real_robot_analysis.md)
come from these scripts and from the CSV logs in `data/`.

## 6.2 Re-rendering the videos

The raw footage (a 3840×2160 screen recording and five phone videos, several hundred MB) is not in the repository.
If you have it:

```bash
export RAW_GAZEBO=/path/to/Screencast_from_2026-10-23_10-45-28.webm
export RAW_REAL_DIR=/path/to/folder_with_IMG_6446_to_IMG_6450.mov
bash analysis/make_videos.sh              # needs ffmpeg; writes media/videos/*.mp4 and media/gifs/*.gif
FORCE=1 bash analysis/make_videos.sh      # rebuild even if the files exist
```

The two one-lap blower videos are built by `analysis/make_videos_onelap.sh` (it needs `IMG_1752.MOV` and `IMG_1754.MOV`
in `RAW_REAL_DIR`).

To render one run with your own footage and log, use
[`analysis/render_live_video.py`](../analysis/render_live_video.py) (see its docstring for all options).
The only things it needs are the CSV log and two numbers that synchronise log and footage
([section 3.5](03_experimental_protocol.md#35-synchronising-footage-and-logs)).

## 6.3 Running the controller

### Requirements

* Ubuntu with ROS 2 (Humble or Jazzy), `turtlebot3` packages, `colcon`.
* For simulation: `turtlebot3_gazebo` for your ROS 2 distribution.
* For the real robot: the TurtleBot3 `bringup` running on the robot, same `ROS_DOMAIN_ID` on the PC.

### Build

```bash
mkdir -p ~/ws/src && cd ~/ws/src
cp -r <this repo>/ros2_ws/src/ast_tracker .          # or add this repository to the workspace
cd ~/ws && colcon build --symlink-install --packages-select ast_tracker
source install/setup.bash
```

### Gazebo

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo empty_world.launch.py                      # terminal 1
ros2 run ast_tracker identify_tau --ros-args -p use_sim_time:=true        # terminal 2: gives tau_v, tau_w
TAU="-p tau_v:=0.08 -p tau_w:=0.05"                                       # use your values
ros2 run ast_tracker ast_tracker --ros-args -p use_sim_time:=true $TAU \
    -p traj:=circle -p scenario:=paper -p mode:=ast -p w_glitch:=1000 \
    -p log_file:=$PWD/circle_paper_ast.csv
```

`mode:=st|ast`, `scenario:=plain|paper`, `traj:=circle|eight`. `w_glitch:=1000` switches the glitch rejection off, which
reproduces the published runs; omit it to use the glitch rejection (recommended on the real robot).
The run takes 125.7 s of simulated time and ends by itself.

### Real robot

```bash
# on the robot (ssh):  export TURTLEBOT3_MODEL=burger ROS_DOMAIN_ID=30 && ros2 launch turtlebot3_bringup robot.launch.py
# on the PC:
export ROS_DOMAIN_ID=30
ros2 topic list                       # /odom and /cmd_vel must be visible
ros2 run ast_tracker identify_tau     # then:  export TAU_V=<tau_v> TAU_W=<tau_w>
cd ~/ws/src/ast_tracker
./run_real.sh ast plain dry           # gentle first test: 0.08 m/s circle, speed limit 0.15 m/s; Ctrl+C after a minute
./run_real.sh ast plain               # nominal scenario
./run_real.sh ast paper               # paper scenario (3 laps)
./run_jump.sh ast                     # one lap, centre jump (-0.3,-0.3) m for 9 s     (env: JUMP_DUR, JUMP_DX, JUMP_DY, T_DIST)
./run_model.sh ast                    # one lap, model error x1.5 in the controller's drift term for 12 s (env: UNC_SCALE, MODEL_DUR)
./run_blower.sh ast                   # one lap, nothing injected; push the robot with a leaf blower
MAX_ODOM_AGE=1.0 ./run_blower.sh st   # tolerate a 1 s odometry gap (WiFi) before the safety stop
```
The node prints a `settings | build: ...` line at start-up; check it before recording.

Safety: clear about 3.5 m × 2.5 m of smooth floor, keep a hand near the power switch, Ctrl+C stops the robot,
the node also stops by itself on lost odometry or a tracking error above 1 m.
Logs are written to `~/results_real/`.

### Plotting your own runs

```bash
python analysis/plot_results.py st_run.csv ast_run.csv --labels ST AST --out comparison.png --title "my runs"
```
