#!/usr/bin/env bash
# One-time setup on Ubuntu 22.04 with ROS 2 Humble. Downloads and builds into ./third_party. Takes 30 to 60 minutes.
# First install the system packages (needs sudo):
#   sudo apt install ros-humble-{slam-toolbox,pcl-conversions,image-transport,cv-bridge,robot-state-publisher,joint-state-publisher} \
#                    libglm-dev libsdl2-dev libfreetype6-dev libgl1-mesa-dev libegl1-mesa-dev python3-pip \
#                    gazebo libgazebo-dev ros-humble-{gazebo-ros-pkgs,xacro,laser-geometry,tf2-geometry-msgs} libeigen3-dev protobuf-compiler libprotobuf-dev python3-opencv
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
# UUV Simulator for Gazebo 11 (Plankton, Apache-2.0), used by mode:=uuv
if [ ! -d "$TP/plankton" ]; then
  git init -q "$TP/plankton"
  git -C "$TP/plankton" fetch -q --depth 1 https://github.com/Liquid-ai/Plankton.git 47dab94c5fe6c61758a1447f2a758c2165c605e2
  git -C "$TP/plankton" checkout -q FETCH_HEAD
  git -C "$TP/plankton" apply "$ROOT/uuv_ws/patches/plankton-humble.patch"           # small fixes for Humble and the DVL
fi
for p in uuv_gazebo_plugins/uuv_gazebo_plugins uuv_gazebo_plugins/uuv_gazebo_ros_plugins uuv_gazebo_plugins/uuv_gazebo_ros_plugins_msgs \
         uuv_gazebo_worlds uuv_sensor_plugins/uuv_sensor_ros_plugins uuv_sensor_plugins/uuv_sensor_ros_plugins_msgs; do
  ln -sfn "../../third_party/plankton/$p" "$ROOT/uuv_ws/src/$(basename "$p")"
done
# -j4 and the gold linker: with more jobs the build runs out of memory, and the default linker can hang
(cd "$ROOT/uuv_ws" && MAKEFLAGS=-j4 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
   -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=gold -DCMAKE_MODULE_LINKER_FLAGS=-fuse-ld=gold -DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=gold)

echo "Done. Next:  cd ros2_ws && source tools/env.sh && tools/start_amrov.sh mode:=uuv"
