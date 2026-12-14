#!/bin/bash
# Start the UUV Simulator (BlueROV2 Heavy + Ping360 + DVL).  Args go to the launch file, e.g. gui:=false.  Stop with tools/stop_uuv.sh
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"; export ROS_DOMAIN_ID=79
mkdir -p "$WS/run"
[ -f "$WS/run/pgid" ] && kill -0 -- "-$(cat "$WS/run/pgid")" 2>/dev/null && { echo "already running; stop it first: tools/stop_uuv.sh"; exit 1; }
(echo > /dev/tcp/127.0.0.1/11356) 2>/dev/null && { echo "another Gazebo already uses port 11356"; exit 1; }
setsid -f bash -c 'echo $$ > "$1/run/pgid"; shift; exec ros2 launch amrov_uuv uuv.launch.py "$@"' _ "$WS" "$@" > "$WS/run/uuv.log" 2>&1
echo "started; log: $WS/run/uuv.log"
