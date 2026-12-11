#!/usr/bin/env bash
# Start AMROV in the background and print the screen address.  tools/start_amrov.sh [mode:=sim|real] [rviz:=true]   Stop: tools/stop_amrov.sh
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; source "$HERE/env.sh"; cd "$AMROV_WS"; mkdir -p amrov_logs
[ -f .amrov.pid ] && kill -0 "$(cat .amrov.pid)" 2>/dev/null && { echo "already running; tools/stop_amrov.sh first"; exit 1; }
setsid ros2 launch amrov_nav amrov.launch.py "$@" > amrov_logs/launch.log 2>&1 &
echo $! > .amrov.pid; echo "started. Open http://127.0.0.1:8080   (log: amrov_logs/launch.log)"
