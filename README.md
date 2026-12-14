<div align="center">

<img src="images/banner.svg" alt="AMROV: Autonomous and Multifunctional Underwater ROV. DVL, scanning sonar, IMU and depth, camera and SLAM" width="100%">

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![ArduSub](https://img.shields.io/badge/ArduSub-4.7-1f6feb)
![Gazebo](https://img.shields.io/badge/Gazebo-11-f58113)
![Screen](https://img.shields.io/badge/control_screen-8_pages-0b7285)
![Screen test](https://img.shields.io/badge/screen_test-40%2F40-2f9e44)
![Tested](https://img.shields.io/badge/tested-in_simulation_only-orange)

**[See it move](#-see-it-move) · [The screen](#-the-control-screen) · [How it works](#-how-it-works) · [Sonar](#-adaptive-sonar) · [Maps](#-two-live-maps) · [Driving](#-driving-itself) · [Safety](#-safety) · [Vehicle](#-the-vehicle) · [Results](#-results) · [Run it](#-run-it)**

</div>

> [!IMPORTANT]
> **Everything moving on this page is a computer simulation.** AMROV's semi-autonomy has not yet run on a real vehicle.
>
> | When | What |
> |:--:|---|
> | Aug 2023 | The idea: DVL + sonar + SLAM on the team's ROV (concept only, not built then) |
> | Oct 2023 | Mechanical design files exported (SolidWorks) |
> | 2026 | The software in this repository was written and tested, in simulation |

**AMROV** is a low-cost underwater robot that **knows where it is without GPS**, **builds its own map** of water it has never seen, and **goes where you click**, while the operator can take over at any moment.

## 🎬 See it move

<div align="center">
<img src="media/scan_3d.webp" alt="Animation: the vehicle turns at several depths while a 3D map of the pool builds up on the screen" width="100%">
<br><sub><b>3D scan.</b> The vehicle turns once at each depth. Sonar gives the shape, the camera adds colour, the DVL finds the floor.</sub>
</div>

<table>
<tr>
<td width="50%"><img src="media/around_pillar.webp" alt="Animation: the planned route bends around a pillar" width="420"><br><sub><b>Around an obstacle.</b> The route bends round the pillar.</sub></td>
<td width="50%"><img src="media/change_depth.webp" alt="Animation: the vehicle changes depth while travelling" width="420"><br><sub><b>Depth on the move.</b> Pick a depth, click a point.</sub></td>
</tr>
<tr>
<td><img src="media/obstacle_guard.webp" alt="Animation: the operator drives at a wall and the guard brakes" width="420"><br><sub><b>Obstacle guard.</b> Driven at a wall by hand, it brakes; closest 0.91 m.</sub></td>
<td><img src="media/reef_survey.webp" alt="Animation: a survey over a reef while camera pictures are stitched into a map" width="420"><br><sub><b>Survey and photo map.</b> Pictures are stitched onto the bottom as it drives.</sub></td>
</tr>
<tr>
<td><img src="media/reef_slope.webp" alt="Animation: the vehicle climbs a slope from 10 metres to 5 metres of water" width="420"><br><sub><b>Up the slope.</b> It keeps its height over a bottom that rises from 10 m to 5 m.</sub></td>
<td><img src="media/follow_pool.webp" alt="Animation: follow camera behind the vehicle in the pool" width="420"><br><img src="media/follow_reef.webp" alt="Animation: follow camera behind the vehicle over the reef" width="420"><br><sub><b>Follow camera</b> in the pool and over the reef.</sub></td>
</tr>
</table>

▶ **Full demo videos** (1080p, with captions, 3× speed): [pool, 2 min 47 s](media/AMROV_pool.mp4?raw=true) · [sloping reef, 1 min 36 s](media/AMROV_reef.mp4?raw=true)

<sub>The animations above are sped up further. The videos were recorded on the earlier one-page screen. The newer eight-page screen is shown next.</sub>

## 🖥 The control screen

One page in your browser, no internet and no external libraries. Eight views:

<div align="center">
<img src="media/screen_tour.webp" alt="Animation: a tour through the eight pages of the control screen" width="100%">
</div>

<table>
<tr>
<td width="50%"><img src="media/screen_survey.webp" alt="Animation of the new screen: the map grows while the vehicle surveys the reef" width="420"><br><sub><b>Survey over the reef</b>, on the Navigate page.</sub></td>
<td width="50%"><img src="media/dashboard_live.webp" alt="Animation of the new dashboard with live camera, sonar sweep and map" width="420"><br><sub><b>Live dashboard</b>: camera, map and the sonar sweeping.</sub></td>
</tr>
</table>

| | |
|:--:|:--:|
| <img src="images/screen/dashboard.png" alt="Dashboard page"><br>**Dashboard** · camera, 3D map, sonar, health, events | <img src="images/screen/pilot.png" alt="Pilot page"><br>**Pilot** · heads-up display, sticks, compass, horizon, gripper, lights |
| <img src="images/screen/navigate_mission.png" alt="Navigate page running a mission"><br>**Navigate** · click to go, waypoint missions | <img src="images/screen/survey_plan.png" alt="Navigate page with a survey plan"><br>**Survey** · two clicks make the survey lines |
| <img src="images/screen/sonar.png" alt="Sonar page"><br>**Sonar** · sweep, echo strength, nearest objects | <img src="images/screen/photo_map.png" alt="Photo map page"><br>**Photo map** · stitched top view with track |
| <img src="images/screen/sensors.png" alt="Sensors page"><br>**Sensors** · charts, thrusters, position filter | <img src="images/screen/data.png" alt="Data page"><br>**Data** · logs, video, snapshots, saved missions |

<details>
<summary><b>Settings page, and every control</b></summary>
<br>
<img src="images/screen/settings.png" alt="Settings page" width="100%">

| Key | Does | Key | Does |
|---|---|---|---|
| `W` `S` | forward, back | `R` `F` | up, down |
| `A` `D` | left, right | `Space` | stop and hold |
| `Q` `E` | turn left, right | `1` … `8` | switch page |

A gamepad and on-screen sticks work too.
</details>

## 🧠 How it works

```mermaid
flowchart LR
    subgraph Sensors
      I[IMU + compass]
      D[Depth]
      V[DVL<br/>speed over the bottom]
      S[Ping360<br/>scanning sonar]
      C[Cameras<br/>front and down]
    end
    I & D & V --> AS[ArduSub<br/>EKF3 position + stabilisation]
    S --> MC[scan_node<br/>corrects for motion]
    AS --> SL[slam_toolbox<br/>drift correction]
    MC --> SL
    S --> M3[map3d<br/>3D map]
    C --> M3
    C --> MO[mosaic<br/>photo map]
    V --> M3 & MO
    SL --> G[guidance<br/>hold, go to, survey, scan]
    M3 --> P[planner<br/>3D route] --> G
    G --> AS
    G --> SP[sonar_pilot<br/>where to look] --> S
    UI([Control screen]) <--> G
    AS --> T[8 thrusters]
```

| Sensor | Answers | Used for |
|---|---|---|
| IMU + compass | Which way am I pointing and tilting? | Stabilising, heading |
| Depth (pressure) | How deep am I? | Depth hold, the Z of the map |
| DVL | How fast am I moving, and how high above the bottom? | Position without GPS, height hold |
| Ping360 sonar | What is around me? | Walls and obstacles, SLAM, 3D map |
| Cameras | What does it look like? | Live view, map colour, photo map |

**Sensor fusion** runs inside ArduSub (its EKF3 filter) with GPS switched off. **SLAM** then corrects drift by recognising walls in the sonar. The methods are long established ones: Kalman filtering, graph SLAM, occupancy mapping, A* search and ORB feature matching.

<details>
<summary><b>The programs (ROS 2 nodes) and what each one does</b></summary>

| Node | Job |
|---|---|
| `autopilot_link` | Talks MAVLink to ArduSub; neutral thrust if drive commands stop for 0.4 s |
| `dvl_node` | Reads the DVL and feeds the autopilot |
| `ping360_node` | Drives the sonar head |
| `sonar_pilot_node` | Chooses sector and range for the sonar |
| `scan_node` | Turns sweeps into motion-corrected scans for SLAM |
| `map3d_node` | Builds the 3D map |
| `mosaic_node` | Builds the photo map |
| `guidance_node` | Holding, travelling, surveys, scans, missions, guard |
| `amrov_gui` | Serves the control screen |
| `uuv_bridge` | Simulator only: turns Gazebo into devices that speak like the real ones |

The drivers talk to the simulator the same way they would talk to the real devices.
</details>

## 📡 Adaptive sonar

A Ping360 is a mechanical sonar: each ping waits for its echo and then the head steps. It only gets faster by looking at **less**.

<div align="center">
<img src="images/sonar_modes.svg" alt="Animation of three sonar modes: all round, look ahead and close look, each sweeping at its calculated speed" width="100%">
</div>

While travelling it looks where it is going and still looks all round every 12 seconds. In tight places it shortens its range; in open water it reaches further (4 to 20 m).

## 🗺 Two live maps

Nothing is preloaded: no arena, floor or depth. Both maps grow from what the sensors see.

<table>
<tr>
<td width="50%" valign="top">

**3D map**, from sonar, depth and DVL

* 10 cm cells
* Each echo makes a cell more likely solid
* Each beam that passes through makes it less likely
* So ghosts fade when looked through again
* The camera only adds colour

In the pool test **97 %** of the map lay within 30 cm of the real walls and objects.

</td>
<td width="50%" valign="top">

**Photo map**, from the down camera

* Each picture is laid flat on the bottom using position, heading and DVL height
* Nudged into place by matching ORB features
* Where pictures overlap, the best view wins, so it stays sharp
* Saved as one picture

<img src="images/sim/saved_photo_map.png" alt="Photo map of the simulated reef saved as one picture" width="420">

</td>
</tr>
</table>

## 🧭 Driving itself

```mermaid
sequenceDiagram
    autonumber
    actor O as Operator
    participant G as Guidance
    participant P as Planner
    participant A as ArduSub
    O->>G: click a point, at a chosen depth
    G->>G: armed? position believable? DVL lock?
    G->>P: route, keeping 0.7 m from the map
    P-->>G: waypoints round the obstacles
    loop 20 times a second
        G->>A: forward, sideways, turn, up or down
        G->>P: new echo on the route? re-plan
    end
    G-->>O: arrived, holding position
    Note over O,A: any hand on the controls pauses the automation
```

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Hold : hold position
    Hold --> GoTo : click the map
    Hold --> Survey : survey pattern
    Hold --> Scan : 3D scan here
    Hold --> Return : return home
    GoTo --> Hold : arrived
    Survey --> Hold : finished
    Scan --> Hold : finished
    Return --> Hold : home
```

**Height above the bottom** instead of a fixed depth, so a reef that rises is followed, not hit:

<div align="center">
<img src="images/height_hold.svg" alt="Animation: the vehicle keeps 1.5 m above a bottom that rises from 10 m to 5 m" width="100%">
</div>

## 🛟 Safety

```mermaid
flowchart TD
    A{Your hand on<br/>the controls?} -->|yes| M[You drive.<br/>Automation pauses]
    A -->|no| B{Position<br/>believable?}
    B -->|no| X[Automation off,<br/>manual mode]
    B -->|yes| C{DVL sees<br/>the bottom?}
    C -->|no| H[Depth hold only]
    C -->|yes| D{Something<br/>too close?}
    D -->|yes| S[Slow, then stop]
    D -->|no| R[Automation runs]
```

* Drive commands that stop for **0.4 s** make the thrusters neutral.
* If the screen goes quiet for 5 s, the vehicle holds position. If the DVL loses the bottom, only depth is held.
* The guard starts slowing at **1.6 m**, stops hand driving at **0.8 m** (both adjustable).
* Depth is limited so the automation never goes past the housing limit set on the vehicle.
* **STOP holds position. Disarm stops the thrusters.** Keep a physical power cut-off on a real vehicle.

## 🤖 The vehicle

<table>
<tr>
<td width="50%"><img src="images/sim/vehicle_pool.png" alt="The simulated vehicle between pillars in the pool" width="420"><br><sub>In the simulated pool (Gazebo)</sub></td>
<td width="50%"><img src="images/sim/vehicle_reef.png" alt="The simulated vehicle over the reef" width="420"><br><sub>Over the simulated reef</sub></td>
</tr>
<tr>
<td><img src="images/sim/pool.png" alt="Overview of the simulated pool with walls, pillars and a block" width="420"><br><sub>The test pool: walls, two pillars, one block</sub></td>
<td><img src="images/amrov_heavy.png" alt="BlueROV2 Heavy style model with sonar on top and DVL underneath" width="420"><br><sub>8 thrusters, sonar on top, DVL underneath</sub></td>
</tr>
</table>

The simulation uses open **BlueROV2 Heavy** geometry as a stand-in; it is not a model of the team's own frame.

### The team's own design (2023)

<div align="center"><img src="images/design/spectre_logo.png" alt="Spectre Robotics logo" width="150"></div>

Rendered from the original CAD files, with sizes read from the files:

<img src="images/design/hull.png" alt="Pressure hull parts" width="100%">
<details>
<summary><b>Electronics tray, batteries, frame and mounts</b></summary>
<br>
<img src="images/design/internals.png" alt="Trays and battery parts" width="100%">
<img src="images/design/mounts.png" alt="Frame, clamps and holders" width="100%">
</details>

## ✅ Results

| Test (all in simulation) | Result | Run |
|---|---|---|
| Every page of the control screen, checked against what the simulated vehicle did | **40 / 40** | 14 Dec 2026 |
| Pool demo: scan, go to, round a pillar, change depth, guard, return | **11 / 11** | 13 Dec 2026 |
| Reef demo: height hold, survey, climb the slope, photo map | **8 / 8** | 13 Dec 2026 |
| Accuracy of going to a clicked point (pool demo) | 0.23 – 0.33 m | 13 Dec 2026 |
| Height held up the slope (1.5 m asked) | 1.3 – 1.9 m | 13 Dec 2026 |
| Unit tests of the navigation logic | **31 / 31** | 14 Dec 2026 |

**SLAM with a deliberately bad DVL** (10 % scale error, 8° mounting error), two laps, lightweight simulator, 11 December, before later changes:

<img src="images/slam_results.png" alt="True, odometry and SLAM paths, and position error over time" width="100%">

Mean position error fell from 0.58 m to 0.37 m in one run and from 0.56 m to 0.36 m in another. On a closed lap this error cancels out, so at the finish plain odometry can be nearer.

## 🚧 Not done yet

* **No real hardware.** See [`docs/real-vehicle.md`](docs/real-vehicle.md) before trying.
* Simulated sonar and water are far cleaner than real ones: no acoustic noise or beam width, no current.
* The photo map needs a downward camera and a fairly clear view of the bottom.

## ▶ Run it

Ubuntu 22.04 with ROS 2 Humble. Install the system packages listed at the top of [`tools/setup.sh`](tools/setup.sh), then:

```bash
git clone https://github.com/AmeedNazhurudeen/AMROV.git && cd AMROV
tools/setup.sh                                   # downloads and builds ArduSub and the simulators (30 to 60 min)
cd ros2_ws && source tools/env.sh
tools/start_amrov.sh mode:=uuv                   # pool; open http://127.0.0.1:8080
tools/start_amrov.sh mode:=uuv world:=reef       # sloping reef instead
tools/stop_amrov.sh
tools/run_gui_check.sh                           # the screen test (needs Google Chrome)
```

`mode:=sim` is a lighter simulator with no 3D window, `mode:=stonefish` uses Stonefish, `mode:=real` is for a vehicle.

> [!NOTE]
> `tools/setup.sh` has not been tried on a clean computer.

## 🗂 Repository

| Folder | Inside |
|---|---|
| [`ros2_ws/src/amrov_nav`](ros2_ws/src/amrov_nav) | Drivers, SLAM setup, 3D map, photo map, planner, guidance, adaptive sonar |
| [`ros2_ws/src/amrov_gui`](ros2_ws/src/amrov_gui) | The control screen |
| [`ros2_ws/tools`](ros2_ws/tools) | Start, stop and automated tests |
| [`uuv_ws`](uuv_ws) | Gazebo vehicle, pool and reef worlds |
| [`hardware/design_files`](hardware/design_files) | Battery holder and front plate (STEP, STL, G-code) |
| [`media`](media) | Animations and demo videos |

Related: **[SEER](https://github.com/AmeedNazhurudeen/SEER)**, the plug-and-play ROV this grew from.

## 👥 Team

Vehicle design and concept: **Spectre Robotics** (Ameed Nazhurudeen, Karthik, Bala, Muthu). Software in this repository: Ameed Nazhurudeen.

<div align="center"><sub>M.Sc. Mobile Robotics, University of Bonn · Third-party credits in <a href="NOTICE">NOTICE</a></sub></div>
