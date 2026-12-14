"""End-to-end check of the semi-autonomy in UUV Simulator. Commands go through the control screen's web API; results are
judged against Gazebo's true position. Run with the stack started as: tools/start_amrov.sh mode:=uuv gui:=false"""
import json, math, os, subprocess, sys, tempfile, time, urllib.request
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String

BASE = "http://127.0.0.1:%s" % os.environ.get("AMROV_GUI_PORT", "8080")
SHOT = sys.argv[1] if len(sys.argv) > 1 else ""
rclpy.init(); n = Node("checker"); truth = {}
def on_truth(o):
    p, q = o.pose.pose.position, o.pose.pose.orientation
    truth["t"] = (p.x, p.y, -p.z, math.atan2(2 * (q.w * q.z), 1 - 2 * q.z * q.z))
n.create_subscription(Odometry, "/amrov/sim/truth", on_truth, 10)
fault = n.create_publisher(String, "/amrov/sim/fault", 10)
results, S, beam_seq, map_v, cells = [], {}, 0, 0, []
def spin(sec=0.05):
    e = time.time() + sec
    while time.time() < e: rclpy.spin_once(n, timeout_sec=0.02)
def get(path):
    return urllib.request.urlopen(BASE + path, timeout=5).read()
def state():
    global S, beam_seq, map_v, cells
    S = json.loads(get(f"/state?beam={beam_seq}&map={map_v}")); beam_seq, map_v = S["beam_seq"], S["map_version"]
    if "map" in S: cells = S["map"]
    spin(0.05); return S
def post(path, body, ctype="application/json"):
    req = urllib.request.Request(BASE + path, data=json.dumps(body).encode(), headers={"Content-Type": ctype})
    try: return urllib.request.urlopen(req, timeout=5).status
    except urllib.error.HTTPError as e: return e.code
def cmd(action, **kw): post("/cmd", dict(action=action, **kw)); spin(0.3); return state()
def G(): return S.get("guidance") or {}
def V(): return S.get("vehicle") or {}
def wait(cond, timeout, manual=None):
    e = time.time() + timeout
    while time.time() < e:
        if manual: post("/manual", manual)
        try:
            state()
            if cond(): return True
        except (KeyError, TypeError, OSError, IndexError): pass
        spin(0.1)
    return False
def run_for(sec, manual=None): wait(lambda: False, sec, manual)
def dist(x, y): return math.hypot(truth["t"][0] - x, truth["t"][1] - y)
def check(name, ok, detail=""): results.append((name, bool(ok))); print(f"[{'PASS' if ok else 'FAIL'}] {name}  {detail}", flush=True)
def goto(x, y, timeout=90):
    cmd("goto", x=x, y=y); wait(lambda: G().get("mode") == "goto", 3)
    return wait(lambda: G().get("mode") == "hold", timeout)

# ---- the pool in UUV Simulator (amrov_pool.world): walls at +-6 m, a pillar and a post ----
OBST = [(3.0, 2.0, 0.25), (2.5, -3.0, 0.15)]                        # centre, half width
HALF = 0.29                                                          # half width of the vehicle
def clearance(x, y):
    d = min(6.0 - abs(x), 6.0 - abs(y))
    for ox, oy, h in OBST: d = min(d, math.hypot(max(abs(x - ox) - h, 0.0), max(abs(y - oy) - h, 0.0)))
    return d

closest = [9.0]
def travel(name, x, y, timeout=150, tol=0.8):
    cmd("goto", x=x, y=y); wait(lambda: G().get("mode") == "goto", 4)
    legs, low, t0 = list(G().get("waypoints", [])), [9.0], time.time()
    def arrived():
        low[0] = min(low[0], clearance(*truth["t"][:2]))
        if len(G().get("waypoints", [])) > len(legs): legs[:] = G()["waypoints"]
        return G().get("mode") == "hold"
    done = wait(arrived, timeout); closest[0] = min(closest[0], low[0])
    err = dist(x, y)
    check(name, done and err < tol and low[0] > HALF,
          f"error {err:.2f} m, {len(legs)} leg(s), {time.time()-t0:.0f} s, closest to anything {low[0]:.2f} m, {G().get('reason','')} {G().get('message','')}")

check("control screen answers", wait(lambda: V().get("link") is True, 90), "autopilot link up")
check("EKF reports a position without GPS (DVL + IMU + depth)", wait(lambda: V().get("has_position") and G().get("pose"), 60))
check("DVL has bottom lock", wait(lambda: S["dvl"]["valid"], 15))
check("Ping360 beams reach the screen", wait(lambda: S["beam_seq"] > 100, 30), f"{S.get('beam_seq')} beams")
check("camera image reaches the screen", wait(lambda: get("/camera.jpg")[:2] == b"\xff\xd8", 20))
wait(lambda: "t" in truth, 10)
cmd("arm"); check("arm from the screen", wait(lambda: V().get("armed"), 40), f"{V().get('mode')} {V().get('texts', [])[-2:]}")
cmd("depth", value=1.5)
check("dives to 1.5 m", wait(lambda: abs(truth["t"][2] - 1.5) < 0.25, 60), f"true depth {truth['t'][2]:.2f}")
run_for(8); check("holds depth", abs(truth["t"][2] - 1.5) < 0.25, f"true depth {truth['t'][2]:.2f}")
hx, hy = truth["t"][:2]; run_for(8); check("holds position", dist(hx, hy) < 0.4, f"drift {dist(hx, hy):.2f} m")
check("SLAM map appears before the vehicle has moved", wait(lambda: G().get("slam") and len(cells) > 100, 40), f"{len(cells)} occupied cells")

travel("waypoint in open water", -2.0, 1.0)
travel("back to the start", 0.0, 0.0)
travel("waypoint hidden behind the pillar: goes round it", 4.5, 3.0)
travel("far corner", -4.0, 4.0)
travel("other corner", -4.0, -3.0)
travel("waypoint hidden behind the post: goes round it", 4.3, -3.2)
def to_surface(x, y):
    d = min(abs(6.0 - abs(x)), abs(6.0 - abs(y)))
    for ox, oy, h in OBST:
        dx, dy = abs(x - ox) - h, abs(y - oy) - h
        d = min(d, math.hypot(max(dx, 0), max(dy, 0)) if max(dx, dy) > 0 else -max(dx, dy))
    return d
state()
good = sum(to_surface(x, y) < 0.3 for x, y in cells) / max(1, len(cells))
check("SLAM map has its walls where the real ones are", len(cells) > 250 and good > 0.8, f"{len(cells)} occupied cells, {100*good:.0f}% within 0.3 m of a true surface")
if SHOT:
    cmd("goto", x=4.5, y=3.0)
    prof = tempfile.mkdtemp()
    chrome = subprocess.Popen(["google-chrome", "--headless=new", "--disable-gpu", f"--user-data-dir={prof}", "--window-size=1600,900", "--timeout=14000", f"--screenshot={SHOT}", BASE + "/"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    for _ in range(400):
        if chrome.poll() is not None: break
        state(); time.sleep(0.1)
    if chrome.poll() is None: os.killpg(chrome.pid, 9)
    wait(lambda: G().get("mode") == "hold", 90)
cmd("goto", x=9.0, y=0.0); check("a click outside the pool is refused", G().get("mode") == "hold" and "outside" in G().get("message", ""), G().get("message", ""))
cmd("goto", x=3.0, y=2.0); msg = G().get("message", "")
check("a click on the pillar goes beside it instead", "nearest safe point" in msg or "obstacle" in msg, msg)
cmd("stop"); run_for(3)
cmd("return"); check("return home", wait(lambda: G().get("mode") == "hold", 150) and dist(0, 0) < 0.8, f"error {dist(0, 0):.2f} m")
cmd("goto", x=-3.0, y=0.0); run_for(3); fault.publish(String(data="dvl_off"))
check("DVL loss stops the mission and holds depth only", wait(lambda: "DVL lost" in G().get("reason", ""), 10), G().get("reason", ""))
fault.publish(String(data="dvl_on")); check("DVL recovers", wait(lambda: S["dvl"]["valid"] is True, 10))
cmd("cancel"); run_for(2)
if G().get("pose"):
    print(f"  info: estimated vs true position at the end: {math.hypot(G()['pose'][0]-truth['t'][0], G()['pose'][1]-truth['t'][1]):.2f} m")
bogus = n.create_publisher(Odometry, "/amrov/odom", 10); spin(1.0)
b = Odometry(); b.pose.pose.position.x, b.pose.pose.position.y, b.pose.pose.position.z = 40.0, 40.0, -1.5; b.pose.pose.orientation.w = 1.0
cmd("goto", x=1.0, y=1.0); bogus.publish(b)                        # inject one impossible position estimate
check("an impossible position estimate stops everything (MANUAL)", wait(lambda: "not believable" in G().get("reason", "") and G().get("mode") == "idle" and V().get("mode") == "MANUAL", 10), f"{V().get('mode')}: {G().get('reason', '')}")
cmd("goto", x=1.0, y=1.0); check("autonomy stays refused until disarm", G().get("mode") == "idle" and "believable" in G().get("message", ""), G().get("message", ""))
cmd("disarm"); check("disarm from the screen", wait(lambda: V().get("armed") is False, 10))
check("never touched a wall, pillar or post", closest[0] > HALF, f"closest {closest[0]:.2f} m (vehicle half width {HALF})")
bad = [r for r in results if not r[1]]
print(f"\nRESULT: {len(results)-len(bad)}/{len(results)} checks passed" + (f"; FAILED: {[b[0] for b in bad]}" if bad else ""))
rclpy.shutdown()
