# ROS 2 workspace

```mermaid
flowchart LR
    M[amrov_msgs<br/>sonar message] --> N[amrov_nav<br/>drivers, maps, guidance]
    D[amrov_description<br/>models] --> N
    N <--> G[amrov_gui<br/>control screen]
```

| Package | What is in it |
|---|---|
| [`amrov_nav`](src/amrov_nav) | Everything that makes the vehicle semi-autonomous |
| [`amrov_gui`](src/amrov_gui) | The eight-page control screen |
| `amrov_msgs` | The sonar beam message |
| `amrov_description` | URDF models and meshes |

## Tools
| Script | Does |
|---|---|
| `tools/start_amrov.sh [mode:=uuv\|sim\|stonefish\|real] [world:=pool\|reef]` | Start everything |
| `tools/stop_amrov.sh` | Stop it |
| `tools/run_gui_check.sh` | Operate every page of the screen and check the vehicle (40 checks) |
| `tools/run_uuv_check.sh` | Drive to points in Gazebo and compare with its true position |
| `tools/run_3d_check.sh` | 3D scan, map accuracy and driving in 3D |
| `tools/run_reef_check.sh` | Height hold and photo map over the reef |
| `tools/run_amrov_check.sh`, `tools/run_slam_check.sh` | The lighter simulator, and SLAM with a bad DVL |

Only the screen check was rerun after the latest changes (14 December 2026).
