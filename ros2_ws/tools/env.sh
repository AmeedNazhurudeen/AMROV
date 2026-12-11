# source this: ROS 2 Humble + AMROV workspace + simulator locations. Isolated ROS domain, localhost only.
AMROV_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; export AMROV_WS
AMROV_ROOT="$(cd "$AMROV_WS/.." && pwd)"; export AMROV_ROOT
source /opt/ros/humble/setup.bash
export ARDUPILOT_HOME="${ARDUPILOT_HOME:-$AMROV_ROOT/third_party/ardupilot}" MAVLINK20=1
SF="$AMROV_ROOT/third_party/stonefish_install"
export LD_LIBRARY_PATH="$SF/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" CMAKE_PREFIX_PATH="$SF${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
[ -f "$AMROV_WS/install/setup.bash" ] && source "$AMROV_WS/install/setup.bash"
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
