#!/usr/bin/env bash
# make_videos.sh - build the nine per-run videos (MP4 + GIF preview) from the raw footage and the logs.
#
# Needs: ffmpeg, python3 with numpy pandas matplotlib pillow.
# The raw footage is NOT in the repository (hundreds of MB); put it somewhere and set
#   RAW_GAZEBO   = the Gazebo screen recording (Screencast_from_2026-10-23_10-45-28.webm)
#   RAW_REAL_DIR = directory with the five phone videos IMG_6446.mov ... IMG_6450.mov
# Frames are cached in $CACHE (re-used if the folders already exist).
#
# Synchronisation (video seconds at which a run starts / ends) was measured by tracking the robot
# in the footage: the run starts when the robot begins to move and ends when it stops.  See
# docs/03_experimental_protocol.md, section "Synchronising footage and logs".
set -euo pipefail
cd "$(dirname "$0")/.."
RAW_GAZEBO=${RAW_GAZEBO:-raw/Screencast_from_2026-10-23_10-45-28.webm}
RAW_REAL_DIR=${RAW_REAL_DIR:-raw}
CACHE=${CACHE:-build/frames}
OUTV=media/videos; OUTG=media/gifs
mkdir -p "$CACHE" "$OUTV" "$OUTG"

# ---- 1. footage frames (2.4 frames per second is enough for 10-12x playback) -------------------
if [ ! -d "$CACHE/gazebo" ]; then
  mkdir -p "$CACHE/gazebo"
  # crop = the Gazebo 3D viewport of the 3840x2160 screen recording
  ffmpeg -v error -i "$RAW_GAZEBO" -vf "fps=2.4,crop=2868:1680:132:480,scale=1100:644" -q:v 3 "$CACHE/gazebo/f_%05d.jpg"
fi
for n in 6446 6447 6448 6449 6450; do
  if [ ! -d "$CACHE/$n" ]; then
    mkdir -p "$CACHE/$n"
    ffmpeg -v error -i "$RAW_REAL_DIR/IMG_$n.mov" -vf "fps=2.4,scale=1100:619" -q:v 3 "$CACHE/$n/f_%05d.jpg"
  fi
done

render() {  # name log frames sync_start sync_end controller scenario source speed [extra args...]
  local name=$1 log=$2 frames=$3 s=$4 e=$5 ctl=$6 scen=$7 src=$8 speed=$9; shift 9
  local end_arg=(); [ "$e" != "-" ] && end_arg=(--sync-end "$e")
  if [ -s "$OUTV/$name.mp4" ] && [ -s "$OUTG/$name.gif" ] && [ -z "${FORCE:-}" ]; then echo "skip $name (exists; FORCE=1 to rebuild)"; return; fi
  echo "== $name"
  python3 analysis/render_live_video.py --log "$log" --frames-dir "$frames" --frames-fps 2.4 \
    --sync-start "$s" "${end_arg[@]}" --controller "$ctl" --scenario "$scen" --source "$src" --speed "$speed" \
    --out "$OUTV/$name.mp4" --gif "$OUTG/$name.gif" "$@"
}

# ---- 2. Gazebo (simulation runs slower than real time: both start and end are given) ------------
G=data/gazebo; GZ="Gazebo simulation"
render gazebo_circle_nominal_ST  $G/circle_plain_st.csv  "$CACHE/gazebo"  26.0 200.0 ST  nominal "$GZ" 12
render gazebo_circle_nominal_AST $G/circle_plain_ast.csv "$CACHE/gazebo" 201.0 371.7 AST nominal "$GZ" 12
render gazebo_circle_paper_ST    $G/circle_paper_st.csv  "$CACHE/gazebo" 372.4 545.0 ST  paper   "$GZ" 12 \
       --hidden "401.2-414.6;458.3-467.5;515.0-520.8"
render gazebo_circle_paper_AST   $G/circle_paper_ast.csv "$CACHE/gazebo" 546.3 719.4 AST paper   "$GZ" 12

# ---- 3. Real TurtleBot3 (real-time footage: only the start is needed) -----------------------------
R=data/real; RT="Real TurtleBot3"
render real_circle_nominal_ST  $R/real_circle_plain_st_full_093524.csv  "$CACHE/6446" 5.5 - ST  nominal "$RT" 12
render real_circle_nominal_AST $R/real_circle_plain_ast_full_093926.csv "$CACHE/6447" 6.3 - AST nominal "$RT" 12
render real_circle_paper_ST    $R/real_circle_paper_st_full_094231.csv  "$CACHE/6448" 6.2 - ST  paper   "$RT" 12
render real_circle_paper_AST   $R/real_circle_paper_ast_full_094532.csv "$CACHE/6449" 5.8 - AST paper   "$RT" 12
# First leaf-blower run (AST only, 3 laps). Superseded by the one-lap ST/AST blower videos (analysis/make_videos_onelap.sh);
# set OLD_BLOWER=1 to rebuild it. The video starts 4 s after the run started (sync-start = -4); windows are in run time.
# (use --blur-top 0.30 to blur the top band of the frame if you want to hide a person)
if [ -n "${OLD_BLOWER:-}" ]; then
render real_circle_nominal_AST_leafblower $R/real_circle_plain_ast_full_100539.csv "$CACHE/6450" -4.0 - AST nominal "$RT" 10 \
       --windows "12-21:Leaf blower;70-92:Leaf blower" --t-start 4.0 --note "with a leaf blower pushing the robot"
fi
echo "all videos written to $OUTV and $OUTG"
