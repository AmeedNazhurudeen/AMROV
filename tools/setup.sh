#!/usr/bin/env bash
# One-time setup on Ubuntu 22.04 with ROS 2 Humble. Downloads and builds into ./third_party. Takes about 20 minutes.
# First install the system packages (needs sudo):
#   sudo apt install ros-humble-{slam-toolbox,pcl-conversions,image-transport,cv-bridge,robot-state-publisher,joint-state-publisher} \
#                    libglm-dev libsdl2-dev libfreetype6-dev libgl1-mesa-dev libegl1-mesa-dev python3-pip
# Usage: tools/setup.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; TP="$ROOT/third_party"; mkdir -p "$TP"
python3 -m pip install --user pymavlink bluerobotics-ping "empy==3.3.4" pexpect future

# ArduSub (the autopilot firmware, built as a software-in-the-loop simulator)
[ -d "$TP/ardupilot" ] || git clone --depth 1 --branch Sub-4.7.3 --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot.git "$TP/ardupilot"
(cd "$TP/ardupilot" && ./waf configure --board sitl && ./waf sub)

# Stonefish underwater simulator and its ROS 2 wrapper (GPL-3.0, not redistributed here)
[ -d "$TP/stonefish" ] || git clone --depth 1 --branch v1.6 https://github.com/patrykcieslak/stonefish.git "$TP/stonefish"
cmake -S "$TP/stonefish" -B "$TP/stonefish/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$TP/stonefish_install"
cmake --build "$TP/stonefish/build" -j"$(nproc)" --target install
if [ ! -d "$TP/stonefish_ros2" ]; then
  git clone --depth 1 --branch v1.6 https://github.com/patrykcieslak/stonefish_ros2.git "$TP/stonefish_ros2"
  git -C "$TP/stonefish_ros2" apply "$ROOT/patches/stonefish_ros2-humble.patch"        # one line, for Humble
fi
ln -sfn ../../third_party/stonefish_ros2 "$ROOT/ros2_ws/src/stonefish_ros2"
cp "$TP/stonefish/Tests/Data/propeller.obj" "$ROOT/ros2_ws/src/amrov_nav/stonefish/"

# Build the workspace
set +u; source /opt/ros/humble/setup.bash; set -u
(cd "$ROOT/ros2_ws" && CMAKE_PREFIX_PATH="$TP/stonefish_install:${CMAKE_PREFIX_PATH:-}" colcon build --symlink-install)
echo "Done. Next:  cd ros2_ws && source tools/env.sh && tools/start_amrov.sh mode:=stonefish"
