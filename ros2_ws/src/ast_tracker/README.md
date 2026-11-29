# ast_tracker

ROS 2 package (Humble / Jazzy, `ament_python`) with the (adaptive) super-twisting trajectory-tracking controller for the TurtleBot3.

| executable | purpose |
|---|---|
| `ros2 run ast_tracker ast_tracker` | tracking node: reads `/odom`, publishes `/cmd_vel`, writes a CSV log |
| `ros2 run ast_tracker identify_tau` | step-response test that measures the velocity-loop time constants |
| `./run_real.sh <st\|ast> <plain\|paper> [dry]` | one experiment on the real robot with pre-flight checks |

The mathematics is in `ast_tracker/controller.py` (pure Python, no ROS) and is derived in
[`docs/01_theory.md`](../../../docs/01_theory.md); parameters and safety logic are in
[`docs/02_implementation.md`](../../../docs/02_implementation.md); all commands in
[`docs/06_reproduce.md`](../../../docs/06_reproduce.md).
