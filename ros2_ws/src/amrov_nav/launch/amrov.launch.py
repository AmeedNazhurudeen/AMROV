"""AMROV.  ros2 launch amrov_nav amrov.launch.py mode:=sim|real [rviz:=true]
sim : ArduSub SITL + simulated DVL / Ping360 / camera + the real drivers, SLAM, guidance and control screen
stonefish: ArduSub SITL with Stonefish physics, sonar, DVL and camera (opens a 3-D window; needs a display)
real: the same drivers, SLAM, guidance and screen, talking to the vehicle (config/real.yaml). SITL and simulators are NOT started."""
import os
import subprocess
import urllib.parse
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nvidia_env():
    """Render on the NVIDIA GPU of a hybrid laptop when its driver is healthy; otherwise stay on the default (integrated) GPU."""
    try:
        ok = subprocess.run(["nvidia-smi", "-L"], capture_output=True, timeout=10).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        ok = False
    return {"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia", "__VK_LAYER_NV_optimus": "NVIDIA_only"} if ok else {}


def _nodes(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("sim", "real", "stonefish"):
        raise RuntimeError("mode must be sim, stonefish or real")
    vehicle = LaunchConfiguration("vehicle").perform(context) or ("heavy" if mode == "stonefish" else "standard")
    heavy, gpu = vehicle == "heavy", nvidia_env()
    print("[amrov] vehicle:", vehicle, "| rendering on:", "NVIDIA GPU" if gpu else "default GPU (NVIDIA driver not usable: run nvidia-smi)")
    share = get_package_share_directory("amrov_nav")
    params = os.path.join(share, "config", ("sim" if mode == "stonefish" else mode) + ".yaml")
    desc = get_package_share_directory("amrov_description")
    urdf = open(os.path.join(desc, "urdf", "amrov_heavy.urdf" if heavy else "amrov.urdf")).read().replace("package://amrov_description/", "file://" + urllib.parse.quote(desc) + "/")
    extra = {"autopilot_link": {"n_thrusters": 8 if heavy else 6}, "stonefish_bridge": {"n_thrusters": 8 if heavy else 6},
             "guidance_node": {"speed": 0.3 if heavy else 0.45}}
    node = lambda pkg, exe: Node(package=pkg, executable=exe, name=exe, parameters=[params] + ([extra[exe]] if exe in extra else []), output="screen")
    out = [Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}]),
           Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", parameters=[os.path.join(share, "config", "slam.yaml")], output="screen"),
           node("amrov_nav", "autopilot_link"), node("amrov_nav", "dvl_node"),
           node("amrov_nav", "scan_node"), node("amrov_nav", "guidance_node"), node("amrov_gui", "amrov_gui")]
    if mode != "stonefish":
        out.append(node("amrov_nav", "ping360_node"))       # in Stonefish the simulator turns the sonar head itself
    if mode in ("sim", "stonefish"):
        root, ap = os.environ.get("AMROV_ROOT"), os.environ.get("ARDUPILOT_HOME")
        if not root or not ap:
            raise RuntimeError("source ros2_ws/tools/env.sh first (AMROV_ROOT, ARDUPILOT_HOME)")
        run = os.path.join(root, "ros2_ws", "sitl_run")
        os.makedirs(run, exist_ok=True)
        defaults = os.path.join(ap, "Tools/autotest/default_params/sub.parm") + "," + os.path.join(share, "config", "sitl.parm")
        if heavy:
            defaults += "," + os.path.join(share, "config", "heavy.parm")
        out.append(ExecuteProcess(cmd=[os.path.join(ap, "build/sitl/bin/ardusub"), "-w", "--model", "JSON" if mode == "stonefish" else ("vectored_6dof" if heavy else "vectored"), "--speedup", "1", "--slave", "0",
                                       "--home", "8.5,79.5,0,0", "--defaults", defaults, "--sim-address=127.0.0.1", "-I0"], cwd=run, output="log"))
        if mode == "sim":
            out.append(node("amrov_nav", "sim_devices"))
        else:
            data = os.path.join(share, "stonefish")
            out.append(Node(package="stonefish_ros2", executable="stonefish_simulator", name="stonefish_simulator", output="screen",
                            arguments=[data, os.path.join(data, "amrov_heavy_pool.scn" if heavy else "amrov_pool.scn"), "250.0", "1280", "800", "high" if gpu else "low"],
                            additional_env=dict(gpu, vblank_mode="0", __GL_SYNC_TO_VBLANK="0")))
            out.append(node("amrov_nav", "stonefish_bridge"))
    else:
        out.append(node("amrov_nav", "camera_node"))
    if LaunchConfiguration("rviz").perform(context) == "true":
        out.append(Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(desc, "rviz", "amrov.rviz")], additional_env=gpu))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("mode", default_value="sim"), DeclareLaunchArgument("rviz", default_value="false"), DeclareLaunchArgument("vehicle", default_value=""), OpaqueFunction(function=_nodes)])
