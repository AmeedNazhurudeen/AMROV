"""SLAM stress test: a badly calibrated DVL (set by run_slam_check.sh) and two laps of the pool. Compares position error of
odometry alone with the SLAM-corrected estimate, against ground truth."""
import json, math, time, urllib.request
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

BASE = "http://127.0.0.1:8080"
rclpy.init(); n = Node("slam_checker"); truth = {}
n.create_subscription(Odometry, "/amrov/sim/truth", lambda o: truth.__setitem__("t", (o.pose.pose.position.x, o.pose.pose.position.y, -o.pose.pose.position.z)), 10)
S, rows = {}, []
def spin(s=0.05):
    e = time.time() + s
    while time.time() < e: rclpy.spin_once(n, timeout_sec=0.02)
def state():
    global S
    S = json.loads(urllib.request.urlopen(BASE + "/state", timeout=5).read()); spin(0.05)
def cmd(a, **k):
    urllib.request.urlopen(urllib.request.Request(BASE + "/cmd", data=json.dumps(dict(action=a, **k)).encode(), headers={"Content-Type": "application/json"}), timeout=5); spin(0.3); state()
def wait(c, t, record=False):
    e = time.time() + t
    while time.time() < e:
        try:
            state(); g, o = S["guidance"], S["odom"]
            if record and g.get("pose"):
                rows.append((math.hypot(o["x"] - truth["t"][0], o["y"] - truth["t"][1]), math.hypot(g["pose"][0] - truth["t"][0], g["pose"][1] - truth["t"][1])))
            if c(): return True
        except (KeyError, TypeError, OSError): pass
        spin(0.15)
    return False
assert wait(lambda: S["vehicle"]["link"] and S["guidance"]["pose"] and S["dvl"]["valid"], 90), "stack did not come up"
cmd("arm"); wait(lambda: S["vehicle"]["armed"], 15); cmd("depth", value=1.5); wait(lambda: abs(truth["t"][2] - 1.5) < 0.15, 40)
wait(lambda: False, 12)                                                   # let SLAM take its first sweeps
legs = [(0.0, 6.0), (-1.6, 6.0), (-1.6, 0.0), (0.0, 0.0)] * 2
reached = 0
for x, y in legs:
    cmd("goto", x=x, y=y); wait(lambda: S["guidance"]["mode"] == "goto", 3, True)
    reached += wait(lambda: S["guidance"]["mode"] == "hold", 90, True)
od, sl = [r[0] for r in rows], [r[1] for r in rows]
mean = lambda v: sum(v) / len(v)
print(f"legs reached: {reached}/{len(legs)}   samples: {len(rows)}")
print(f"position error  ODOMETRY ONLY : mean {mean(od):.2f} m   max {max(od):.2f} m   at end {od[-1]:.2f} m")
print(f"position error  WITH SLAM     : mean {mean(sl):.2f} m   max {max(sl):.2f} m   at end {sl[-1]:.2f} m")
cmd("disarm"); rclpy.shutdown()
