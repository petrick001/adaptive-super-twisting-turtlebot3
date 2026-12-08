#!/usr/bin/env bash
# Disturbance 2 (paper period 3): circle centre shifted by (-0.3,-0.3) m for 9 s, one lap.
#   ./run_jump.sh <st|ast> [dry]      optional: JUMP_DUR=9 JUMP_DX=-0.3 JUMP_DY=-0.3 T_DIST=25
exec "$(dirname "$0")/run_real.sh" "${1:?usage: ./run_jump.sh <st|ast> [dry]}" jump ${2:-}
