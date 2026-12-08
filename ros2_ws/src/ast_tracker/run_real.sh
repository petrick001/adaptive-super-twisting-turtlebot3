#!/usr/bin/env bash
# Run one experiment on the REAL TurtleBot3.
#   ./run_real.sh <st|ast> <paper|plain|model|jump|both|blower> [dry]
#   dry = gentle test (slow circle, lower speed limit)
# Optional environment overrides: TAU_V, TAU_W (measured with identify_tau), CMD_TYPE (auto|twist|stamped)
set -e
MODE=${1:?usage: ./run_real.sh <st|ast> <paper|plain|model|jump|both|blower> [dry]}
SCEN=${2:?usage: ./run_real.sh <st|ast> <paper|plain|model|jump|both|blower> [dry]}
DRY=${3:-}
TAU_V=${TAU_V:-0.08}
TAU_W=${TAU_W:-0.05}
CMD_TYPE=${CMD_TYPE:-auto}
MAX_ODOM_AGE=${MAX_ODOM_AGE:-0.5}   # s without odometry before the safety stop (try 1.0 if WiFi hiccups)

OUT=$HOME/results_real
mkdir -p "$OUT"
EXTRA=""; NAME=full
if [ "$DRY" = "dry" ]; then EXTRA="-p w_ref:=0.08 -p v_max:=0.15"; NAME=dry; fi
if [ "$SCEN" = "model" ] || [ "$SCEN" = "jump" ] || [ "$SCEN" = "both" ] || [ "$SCEN" = "blower" ]; then EXTRA="$EXTRA -p gap:=${GAP:-0.5} -p t_dist:=${T_DIST:-25.0}"; fi
if [ "$SCEN" = "model" ]; then EXTRA="$EXTRA -p t_extra:=${T_EXTRA:-15.0} -p model_dur:=${MODEL_DUR:-12.0} -p unc_scale:=${UNC_SCALE:-1.5} -p unc_mode:=${UNC_MODE:-drift}"; fi
if [ "$SCEN" = "jump" ]; then EXTRA="$EXTRA -p t_extra:=${T_EXTRA:-30.0} -p jump_dur:=${JUMP_DUR:-9.0} -p jump_dx:=${JUMP_DX:--0.3} -p jump_dy:=${JUMP_DY:--0.3}"; fi
if [ "$SCEN" = "both" ]; then EXTRA="$EXTRA -p t_dist:=${T_DIST:-28.0} -p t_model:=${T_MODEL:-10.0} -p model_dur:=${MODEL_DUR:-12.0} -p jump_dur:=${JUMP_DUR:-9.0} -p t_extra:=${T_EXTRA:-30.0} -p unc_scale:=${UNC_SCALE:-1.5} -p unc_mode:=${UNC_MODE:-drift} -p jump_dx:=${JUMP_DX:--0.3} -p jump_dy:=${JUMP_DY:--0.3}"; fi
if [ "$SCEN" = "blower" ]; then EXTRA="$EXTRA -p t_extra:=${T_EXTRA:-30.0}"; fi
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
  -p tau_v:="$TAU_V" -p tau_w:="$TAU_W" -p cmd_type:="$CMD_TYPE" -p max_odom_age:="$MAX_ODOM_AGE" \
  $EXTRA -p log_file:="$LOG"
echo "Done. Stop the camera. Log: $LOG"
