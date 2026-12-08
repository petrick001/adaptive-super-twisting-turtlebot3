#!/usr/bin/env bash
# Videos of the one-lap runs (December 2026), rendered by analysis/render_live_video.py.
#   RAW_REAL_DIR=/path/to/folder_with_IMG_1739...IMG_1754.MOV  bash analysis/make_videos_onelap.sh
# Footage is real-time and handheld/static; --sync-start is the footage time [s] at which the run starts (negative:
# the recording started after the run had begun). One lap = the video stops one lap after the robot joined the circle.
set -euo pipefail
: "${RAW_REAL_DIR:?set RAW_REAL_DIR to the folder with the phone videos}"
CACHE=${CACHE:-/tmp/ast_frames}; OUTV=media/videos; OUTG=media/gifs; R=data/real; RT="Real TurtleBot3"
mkdir -p "$OUTV" "$OUTG" "$CACHE"

extract() {  # IMG_number name
  [ -d "$CACHE/$2" ] && return
  mkdir -p "$CACHE/$2"
  f=$(ls "$RAW_REAL_DIR"/IMG_$1.* 2>/dev/null | head -1)
  ffmpeg -v error -i "$f" -vf "fps=4.8,scale=1100:619" -q:v 3 "$CACHE/$2/f_%05d.jpg"
}
render() {  # name log controller scenario sync_start [extra args...]
  local name=$1 log=$2 ctl=$3 scen=$4 s=$5; shift 5
  echo "== $name"
  python3 analysis/render_live_video.py --log "$log" --frames-dir "$CACHE/$name" --frames-fps 4.8 \
    --sync-start "$s" --controller "$ctl" --scenario "$scen" --source "$RT" --speed 6 \
    --out "$OUTV/real_circle_$name.mp4" --gif "$OUTG/real_circle_$name.gif" "$@"
}

# ---- leaf blower (handheld phone). Sync: the robot stops at the end of the lap, 1 s before the footage ends.
# Blower bands (run time) were read from the footage. Use --blur-top 0.30 to blur the top band if you want to hide a person.
extract 1752 blower_AST; extract 1754 blower_ST
render blower_AST $R/real_circle_blower_ast_full_161658.csv AST blower -1.3 \
       --windows "8.3-21.1:LEAF BLOWER;25.9-29.3:LEAF BLOWER"
render blower_ST  $R/real_circle_blower_st_full_162531.csv  ST  blower -7.0 --t-start 7.0 \
       --windows "10.0-24.0:LEAF BLOWER;28.0-30.0:LEAF BLOWER"

# ---- centre jump / model error (static phone camera). Sync: the robot's path in the footage was fitted to the logged
# odometry (homography, 1-4 px residual) and the start offset searched.
if true; then
  extract 1739 jump_AST; extract 1741 jump_ST; extract 1742 model_ST; extract 1743 model_AST
  render jump_AST  $R/real_circle_jump_ast_full_142733.csv   AST jump  3.9
  render jump_ST   $R/real_circle_jump_st_full_143259.csv    ST  jump  1.6
  render model_ST  $R/real_circle_model_st_full_143546.csv   ST  model 1.5
  render model_AST $R/real_circle_model_ast_full_143842.csv  AST model 1.4
fi
