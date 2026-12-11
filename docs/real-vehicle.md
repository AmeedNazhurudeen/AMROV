# Running AMROV semi-autonomy on the real vehicle

**Status: this code has never touched real hardware.** It was tested against ArduSub SITL and against simulated devices that speak the DVL's and Ping360's
protocols. Simulated sonar and water are far cleaner than real ones. Follow the order below and stop at the first thing that is wrong.

## What you need
- Flight controller running **ArduSub** (Pixhawk/Navigator class), a Raspberry Pi with **BlueOS**, 6 thrusters (or 8: set `FRAME_CONFIG 2` and launch with `vehicle:=heavy`), depth sensor (an external one; the board's own barometer is inside the hull).
- **Water Linked DVL A50 or A125**, facing down. Another DVL make needs its own driver.
- **Blue Robotics Ping360**, and a camera. A leak sensor and battery monitor set up in ArduSub.
- A topside computer with this folder, ROS 2 Humble and `slam_toolbox`.
- **Pi + Arduino cannot run this.** The design depends on ArduSub for sensor fusion and stabilisation.

## Setup
1. Flash [BlueOS](https://blueos.cloud) and ArduSub. Calibrate compass and accelerometer in QGroundControl or Cockpit, **with the thrusters mounted**.
2. Set the parameters in `ros2_ws/src/amrov_nav/config/ardusub_dvl.parm`, then reboot. This turns GPS off: the position comes from the DVL.
3. BlueOS → MAVLink Endpoints: add a **UDP client** to the topside computer, port **14551**.
4. BlueOS → Ping Sonar Devices: note the Ping360's UDP port (usually 9092). Video: copy the camera's RTSP address.
5. If the **BlueOS Water Linked DVL extension** is installed it already feeds ArduSub: set `feed_autopilot: false`.
6. Edit `ros2_ws/src/amrov_nav/config/real.yaml`: addresses, dive-site `origin_lat/lon`, sonar mounting, DVL `mount_yaw_deg`, sound speed.

## Bench checks, out of the water, **propellers off**
| Check | How | Pass |
|---|---|---|
| Link | `tools/start_amrov.sh mode:=real`, open http://127.0.0.1:8080 | link OK, mode shown, disarmed |
| Thruster directions | QGroundControl motor test, one at a time | each pushes the way ArduSub's vectored frame expects |
| Compass | turn the vehicle by hand | heading follows, no jumps near the thrusters |
| Camera | look at the screen | live picture |
| Leak sensor | touch it with a wet finger | LEAK pill and message |

## In the water, vehicle tethered, someone ready to cut power
1. **DVL** shows lock; move the vehicle by hand 2 m forward and check the map moves 2 m forward, then sideways to the right. A mirrored or rotated track means `mount_yaw_deg` is wrong.
2. **Sonar:** hold a large object on the vehicle's **right**. It must appear on the right. If it appears on the left, set `clockwise: false`; if rotated, set `offset_deg`.
3. Manual driving, then **Hold depth**, then **Hold position**. Do not continue until position hold is calm.
4. A short **Go to** (1 m), then a small survey. Keep the joystick in hand: any input pauses the automation.
5. Obstacle stop: drive towards a wall at low speed with your hand ready. The sonar only sees what the last sweep saw.

## Limits that matter
- **STOP holds position; it does not cut power.** Disarm to stop the thrusters, and keep a physical power cut-off.
- The sonar sweep takes several seconds. It will not protect against moving objects.
- Without DVL bottom lock (too far from the bottom, soft or very steep ground) there is no position: automation falls back to holding depth.
- SLAM needs walls or structures within range. In open water the position drifts.
- The screen has no password. Keep `host: 127.0.0.1`.
