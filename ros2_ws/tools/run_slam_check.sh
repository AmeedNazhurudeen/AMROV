#!/usr/bin/env bash
# SLAM stress test: DVL with 10 % scale and 8 degree mounting error, two laps. Prints odometry vs SLAM error. ~5 minutes.
export AMROV_SIM_DVL_SCALE="${AMROV_SIM_DVL_SCALE:-1.10}" AMROV_SIM_DVL_MISALIGN="${AMROV_SIM_DVL_MISALIGN:-8.0}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; source "$HERE/env.sh"; cd "$AMROV_WS"; mkdir -p amrov_logs
LOG="$AMROV_WS/amrov_logs/slam_launch.log"
setsid ros2 launch amrov_nav amrov.launch.py mode:=sim > "$LOG" 2>&1 & LP=$!
cleanup() { kill -INT -- -$LP 2>/dev/null; for _ in $(seq 1 20); do kill -0 $LP 2>/dev/null || break; sleep 1; done; kill -KILL -- -$LP 2>/dev/null
  echo "launch log: $LOG (abnormal deaths: $(grep -c 'process has died' "$LOG"), tracebacks: $(grep -c Traceback "$LOG"))"; }
trap cleanup EXIT; sleep 8; python3 "$HERE/check_slam.py"
