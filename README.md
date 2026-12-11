<div align="center">

# AMROV &nbsp;·&nbsp; Autonomous and Multifunctional ROV

### Semi-autonomous underwater robot: **DVL + sonar + IMU fusion**, SLAM and one control screen

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![ArduSub](https://img.shields.io/badge/ArduSub-4.7-1f6feb)
![Stonefish](https://img.shields.io/badge/Simulator-Stonefish_1.6-0b7285)
![Sensors](https://img.shields.io/badge/Sensors-DVL_%7C_Ping360_%7C_IMU_%7C_Depth-2f9e44)
![Tested](https://img.shields.io/badge/tested-in_simulation_only-orange)

<img src="images/control_screen.png" alt="AMROV control screen: camera, scanning sonar, SLAM map, vehicle status and mission controls" width="900">

</div>

> **Status:** everything shown here runs in **simulation**. It has not yet been run on a real vehicle.
> The drivers are written for the real devices; read [`docs/real-vehicle.md`](docs/real-vehicle.md) before trying.

## What it does

| You can | How |
|---|---|
| See everything on one screen | camera, sonar sweep, map, depth, heading, speed, thrusters, battery, leak |
| Drive | keyboard or gamepad, your input always overrides the automation |
| Hold | depth, heading and position |
| Go there | click a point on the map |
| Survey | lawn-mower pattern with length, width and line spacing |
| Stay safe | stops before obstacles; holds if the DVL or the operator screen is lost |

## How it works

```mermaid
flowchart LR
    subgraph Sensors
      I[IMU + compass]
      D[Depth]
      V[DVL A50]
      S[Ping360 sonar]
    end
    I & D --> AS
    V -- velocity --> AS[ArduSub<br/>EKF3 fusion + stabilisation]
    AS -- odometry --> SL
    S -- motion-corrected scans --> SL[slam_toolbox<br/>map + drift correction]
    SL --> G[Guidance<br/>hold, go-to, survey, obstacle stop]
    G --> AS
    UI([Browser control screen]) <--> G
    AS --> T[Thrusters]
```

* **Sensor fusion** happens in ArduSub, with GPS switched off: position comes from the DVL, depth sensor and IMU.
* **SLAM** corrects drift by recognising walls in the sonar. Each slow sonar sweep is first corrected for the vehicle's motion.
* The same code runs in simulation and on the vehicle; only the device addresses change.

## The simulated vehicle

<div align="center">
<img src="images/amrov_heavy.png" alt="BlueROV2 Heavy model with a Ping360 sonar on top and a DVL underneath" width="760">
<br><sub>BlueROV2 Heavy configuration (8 thrusters) with a Ping360 on top and a DVL A50 underneath. A 6-thruster variant is also included.</sub>
</div>

## Verified results

<div align="center">
<img src="images/slam_results.png" alt="Left: true, odometry and SLAM paths over the sonar map. Right: position error over time" width="900">
</div>

| Test | Result |
|---|---|
| End-to-end through the control screen, with real **ArduSub 4.7.3** firmware (software in the loop), 6 thrusters, lightweight simulator | **32 / 32** checks |
| Unit tests of the navigation logic | **12 / 12** |
| Position error with a badly calibrated DVL, two laps, run 1 (mean / max) | odometry 0.58 / 1.11 m &rarr; **SLAM 0.37 / 0.82 m** |
| Same, run 2 (the chart above) | odometry 0.56 / 1.06 m &rarr; **SLAM 0.36 / 0.68 m** |
| Heavy in Stonefish: DVL, Ping360, camera and IMU feeding ArduSub | working; full mission test **not yet passed** |

**What SLAM does not do here:** on a closed lap this DVL error cancels out, so at the finish line plain odometry is closer than SLAM (see the dips in the chart).
SLAM lowers the typical and worst error along the way. Real sonar is much noisier than this simulation.

## Quick start (Ubuntu 22.04, ROS 2 Humble)

```bash
git clone https://github.com/AmeedNazhurudeen/AMROV.git && cd AMROV
# install the system packages listed at the top of tools/setup.sh, then:
tools/setup.sh                                  # builds ArduSub, Stonefish and the workspace (about 20 min)
cd ros2_ws && source tools/env.sh
tools/start_amrov.sh mode:=stonefish            # open http://127.0.0.1:8080      stop: tools/stop_amrov.sh
```

`mode:=sim` is a lighter simulator without a 3-D window, `mode:=real` is for the vehicle. Add `vehicle:=standard` for 6 thrusters.

## Repository

| Folder | Contents |
|---|---|
| [`ros2_ws/src/amrov_nav`](ros2_ws/src/amrov_nav) | ArduSub link, DVL and Ping360 drivers, SLAM setup, guidance, Stonefish scene |
| [`ros2_ws/src/amrov_gui`](ros2_ws/src/amrov_gui) | the control screen (plain Python and one web page) |
| [`ros2_ws/src/amrov_description`](ros2_ws/src/amrov_description) | URDF models and meshes |
| [`ros2_ws/tools`](ros2_ws/tools) | start, stop and automated tests |
| [`hardware/design_files`](hardware/design_files) | AMROV battery holder and front plate (STEP, STL, G-code) |
| [`docs`](docs) | real-vehicle setup and safety checks |

Related: **[SEER](https://github.com/AmeedNazhurudeen/SEER)**, the plug-and-play ROV this grew from.

<div align="center"><sub>Ameed Nazhurudeen · M.Sc. Mobile Robotics, University of Bonn · Third-party credits in <a href="NOTICE">NOTICE</a></sub></div>
