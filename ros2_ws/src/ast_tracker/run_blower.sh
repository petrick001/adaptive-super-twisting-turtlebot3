#!/usr/bin/env bash
# Own scenario: leaf blower. One lap, nothing injected; push the robot with the blower while it drives.
#   ./run_blower.sh <st|ast> [dry]
exec "$(dirname "$0")/run_real.sh" "${1:?usage: ./run_blower.sh <st|ast> [dry]}" blower ${2:-}
