#!/usr/bin/env bash
# Disturbance 1 (paper period 2): model error in the controller (x1.5, drift term only) for 12 s, one lap.
#   ./run_model.sh <st|ast> [dry]     optional: UNC_SCALE=1.5 MODEL_DUR=12 T_DIST=25
exec "$(dirname "$0")/run_real.sh" "${1:?usage: ./run_model.sh <st|ast> [dry]}" model ${2:-}
