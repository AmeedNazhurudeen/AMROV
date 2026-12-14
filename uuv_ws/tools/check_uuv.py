#!/usr/bin/env python3
"""With tools/start_uuv.sh z:=-1.5 running (under water): check the Ping360, DVL, IMU, pressure and the direction of every motion."""
import math, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as Q
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu, FluidPressure
from uuv_sensor_ros_plugins_msgs.msg import DVL
from uuv_gazebo_ros_plugins_msgs.msg import FloatStamped

rclpy.init()
n = Node("check_uuv", parameter_overrides=[Parameter("use_sim_time", value=True)])
last, count = {}, {}
def keep(key):
    def cb(m): last[key] = m; count[key] = count.get(key, 0) + 1
    return cb
for key, typ, topic in (("odom", Odometry, "/bluerov2/pose_gt"), ("scan", LaserScan, "/bluerov2/ping360/scan"), ("dvl", DVL, "/bluerov2/dvl"),
                        ("imu", Imu, "/bluerov2/imu"), ("press", FluidPressure, "/bluerov2/pressure")):
    n.create_subscription(typ, topic, keep(key), Q)
pubs = [n.create_publisher(FloatStamped, f"/bluerov2/thrusters/id_{i}/input", 10) for i in range(8)]
results = []
def check(name, ok, detail=""):
    results.append(ok); print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")
def sim_now(): return last["odom"].header.stamp.sec + last["odom"].header.stamp.nanosec * 1e-9
def run(seconds, cmd):
    """apply thruster commands for a time measured on the simulator's clock; returns the total yaw turned (not wrapped)"""
    while "odom" not in last: rclpy.spin_once(n, timeout_sec=0.1)
    t0 = sim_now(); wall = time.time(); next_pub = 0; turned = 0.0; prev = state()[5]
    while sim_now() - t0 < seconds and time.time() - wall < seconds * 5 + 10:
        if time.time() > next_pub:
            next_pub = time.time() + 0.05
            for i, p in enumerate(pubs):
                m = FloatStamped(); m.header.stamp = last["odom"].header.stamp; m.data = float(cmd[i]); p.publish(m)
        rclpy.spin_once(n, timeout_sec=0.02)
        yaw = state()[5]; turned += math.atan2(math.sin(yaw - prev), math.cos(yaw - prev)); prev = yaw
    return turned
def state():
    p = last["odom"].pose.pose; q = p.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
    return p.position.x, p.position.y, p.position.z, roll, pitch, yaw

end = time.time() + 40
while time.time() < end and not all(k in last for k in ("odom", "scan", "dvl", "imu", "press")):
    rclpy.spin_once(n, timeout_sec=0.2)
missing = [k for k in ("odom", "scan", "dvl", "imu", "press") if k not in last]
check("all sensors publish", not missing, f"missing {missing}" if missing else "")
if missing: raise SystemExit(1)
run(4, [0] * 8); a = state(); c0 = dict(count); t0 = sim_now(); run(6, [0] * 8); b = state(); dt = sim_now() - t0
rate = {k: (count[k] - c0.get(k, 0)) / dt for k in count}
print("      rates [Hz, sim time]: " + "  ".join(f"{k} {v:.1f}" for k, v in sorted(rate.items())))
check("stays put and level with thrusters off", abs(b[2] - a[2]) < 0.15 and abs(b[3]) < 0.05 and abs(b[4]) < 0.05,
      f"depth {-a[2]:.2f} -> {-b[2]:.2f} m, roll {math.degrees(b[3]):.1f} deg, pitch {math.degrees(b[4]):.1f} deg")
s = last["scan"]; r = [x for x in s.ranges if math.isfinite(x)]
def beam(deg): return s.ranges[int(round((math.radians(deg) - s.angle_min) / s.angle_increment)) % len(s.ranges)]
x, y = b[0], b[1]
check("Ping360: 400 beams, walls at the right distance", len(s.ranges) == 400 and len(r) > 390 and abs(beam(180) - (6.0 + x + 0.154)) < 0.3,
      f"{len(r)}/400 returns, ahead {beam(0):.2f} m, left {beam(90):.2f}, behind {beam(180):.2f} (wall expected {6.0 + x + 0.154:.2f}), right {beam(-90):.2f}")
d = last["dvl"]; v = d.velocity
check("DVL: altitude and near-zero velocity at rest", abs(d.altitude - (4.0 - (-b[2]) - 0.195)) < 0.15 and math.hypot(v.x, v.y) < 0.05,
      f"altitude {d.altitude:.2f} m (true {4.0 + b[2] - 0.21:.2f}), velocity {v.x:+.3f} {v.y:+.3f} {v.z:+.3f}")
az = last["imu"].linear_acceleration
check("IMU reads gravity", 9.5 < math.sqrt(az.x**2 + az.y**2 + az.z**2) < 10.1, f"{az.x:+.2f} {az.y:+.2f} {az.z:+.2f} m/s2")
print(f"      pressure {last['press'].fluid_pressure:.1f}")

def move(cmd, seconds=3.0):
    run(5, [0] * 8); a = state(); turned = run(seconds, cmd); v = last["dvl"].velocity; b = state()
    ch, sh = math.cos(a[5]), math.sin(a[5]); dx, dy = b[0] - a[0], b[1] - a[1]
    return ch * dx + sh * dy, -sh * dx + ch * dy, b[2] - a[2], turned, v
P = 40
f, l, u, w, v = move([P, P, -P, -P, 0, 0, 0, 0])
check("forward", f > 0.4 and abs(l) < 0.3 * f and abs(w) < 0.2, f"moved fwd {f:+.2f} left {l:+.2f} m, yaw {math.degrees(w):+.0f} deg, DVL forward speed {v.z:+.2f} m/s (reported in the DVL frame: x down, z forward)")
f, l, u, w, v = move([P, -P, P, -P, 0, 0, 0, 0])
check("sideways left", l > 0.4 and abs(f) < 0.3 * l and abs(w) < math.radians(50), f"moved fwd {f:+.2f} left {l:+.2f} m, yaw {math.degrees(w):+.0f} deg, DVL vy {v.y:+.2f}")
f, l, u, w, v = move([P, -P, -P, P, 0, 0, 0, 0], 2.0)
check("yaw left", w > 0.4 and math.hypot(f, l) < 0.5, f"yaw {math.degrees(w):+.0f} deg, drift {math.hypot(f, l):.2f} m")
f, l, u, w, v = move([0, 0, 0, 0, P, P, P, P])
check("up", u > 0.3 and math.hypot(f, l) < 0.4, f"rose {u:+.2f} m")
f, l, u, w, v = move([0, 0, 0, 0, -P, -P, -P, -P])
check("down", u < -0.3 and math.hypot(f, l) < 0.4, f"{u:+.2f} m")
run(0.5, [0] * 8)
print(f"\n{sum(results)}/{len(results)} checks passed")
