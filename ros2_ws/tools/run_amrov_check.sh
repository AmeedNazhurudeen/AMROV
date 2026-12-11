#!/usr/bin/env bash
# End-to-end test.  tools/run_amrov_check.sh [sim|stonefish]  (stonefish opens a 3-D window). No hardware. ~7 minutes.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; source "$HERE/env.sh"; cd "$AMROV_WS"; mkdir -p amrov_logs
LOG="$AMROV_WS/amrov_logs/check_launch.log"
setsid ros2 launch amrov_nav amrov.launch.py mode:=${1:-sim} > "$LOG" 2>&1 & LP=$!
cleanup() { kill -INT -- -$LP 2>/dev/null; for _ in $(seq 1 20); do kill -0 $LP 2>/dev/null || break; sleep 1; done; kill -KILL -- -$LP 2>/dev/null
  echo "launch log: $LOG (abnormal deaths: $(grep -c 'process has died' "$LOG"), tracebacks: $(grep -c Traceback "$LOG"))"; }
trap cleanup EXIT; sleep 8; python3 "$HERE/check_amrov.py" "$AMROV_WS/amrov_logs/screen_${1:-sim}.png"
