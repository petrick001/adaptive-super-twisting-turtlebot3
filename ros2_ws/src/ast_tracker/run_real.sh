#!/usr/bin/env bash
# Run one experiment on the REAL TurtleBot3.
#   ./run_real.sh <st|ast> <paper|plain> [dry]
#   dry = gentle test (slow circle, lower speed limit)
# Optional environment overrides: TAU_V, TAU_W (measured with identify_tau), CMD_TYPE (auto|twist|stamped)
set -e
MODE=${1:?usage: ./run_real.sh <st|ast> <paper|plain> [dry]}
SCEN=${2:?usage: ./run_real.sh <st|ast> <paper|plain> [dry]}
DRY=${3:-}
TAU_V=${TAU_V:-0.08}
TAU_W=${TAU_W:-0.05}
CMD_TYPE=${CMD_TYPE:-auto}

OUT=$HOME/results_real
mkdir -p "$OUT"
EXTRA=""; NAME=full
if [ "$DRY" = "dry" ]; then EXTRA="-p w_ref:=0.08 -p v_max:=0.15"; NAME=dry; fi
LOG="$OUT/real_circle_${SCEN}_${MODE}_${NAME}_$(date +%H%M%S).csv"

echo "--- pre-flight ---"
ros2 topic list | grep -q "^/odom$"    || { echo "ERROR: /odom not visible. Is the robot bringup running and ROS_DOMAIN_ID=$ROS_DOMAIN_ID correct?"; exit 1; }
ros2 topic list | grep -q "^/cmd_vel$" || { echo "ERROR: /cmd_vel not visible."; exit 1; }
echo "cmd_vel: $(ros2 topic info /cmd_vel 2>/dev/null | head -1)"
echo "mode=$MODE scenario=$SCEN $NAME  tau_v=$TAU_V tau_w=$TAU_W cmd_type=$CMD_TYPE"
echo "log -> $LOG"
echo
echo "Robot on its start mark, facing the circle, area clear, hand near the power switch."
read -r -p "Start camera recording, then press Enter (5 s countdown follows)... " _ < /dev/tty

ros2 run ast_tracker ast_tracker --ros-args \
  -p traj:=circle -p scenario:="$SCEN" -p mode:="$MODE" \
  -p tau_v:="$TAU_V" -p tau_w:="$TAU_W" -p cmd_type:="$CMD_TYPE" \
  $EXTRA -p log_file:="$LOG"
echo "Done. Stop the camera. Log: $LOG"
