"""End-to-end check of the AMROV semi-autonomy stack in simulation. Commands go through the control screen's web API;
results are judged against the simulator's ground truth. Run via tools/run_amrov_check.sh."""
import json, math, os, subprocess, sys, tempfile, time, urllib.request
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from amrov_nav import world

BASE = "http://127.0.0.1:8080"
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

# ---- 1. sensors and screen ----
check("control screen answers", wait(lambda: V().get("link") is True, 60), "autopilot link up")
check("EKF reports a position without GPS (DVL + IMU + depth)", wait(lambda: V().get("has_position") and G().get("pose"), 60))
check("DVL has bottom lock", wait(lambda: S["dvl"]["valid"], 15), str({k: S["dvl"].get(k) for k in ("altitude", "confidence")}) if S.get("dvl") else "")
check("Ping360 beams reach the screen", wait(lambda: S["beam_seq"] > 100, 30), f"{S.get('beam_seq')} beams")
check("camera image reaches the screen", get("/camera.jpg")[:2] == b"\xff\xd8")
check("page loads", b"AMROV Control" in get("/"))
check("cross-site form post is refused", post("/cmd", {"action": "arm"}, "text/plain") == 403)
check("starts disarmed", V().get("armed") is False)
cmd("goto", x=1, y=1); check("autonomy refused while disarmed", G().get("mode") == "idle" and "arm" in G().get("message", ""), G().get("message", ""))

# ---- 2. control ----
cmd("arm"); check("arm from the screen", wait(lambda: V().get("armed"), 15), V().get("mode", ""))
cmd("depth", value=1.5); check("depth command switches ArduSub to ALT_HOLD", wait(lambda: V().get("mode") == "ALT_HOLD", 6), V().get("mode", ""))
check("reaches 1.5 m depth", wait(lambda: abs(truth["t"][2] - 1.5) < 0.15, 40), f"depth={truth['t'][2]:.2f}")
run_for(5); check("holds depth", abs(truth["t"][2] - 1.5) < 0.15, f"depth={truth['t'][2]:.2f}")
hx, hy = truth["t"][0], truth["t"][1]; run_for(2.5, {"sway": 0.5}); pushed = dist(hx, hy)
check("operator input overrides and pauses the automation", G().get("paused") is True and G().get("source") == "operator" and pushed > 0.4, f"moved {pushed:.2f} m")
post("/manual", {}); run_for(1); cmd("resume"); run_for(10)
check("position hold returns after being pushed away", dist(hx, hy) < 0.5, f"error={dist(hx, hy):.2f} m")
check("go to a point clicked on the map", goto(3.0, 1.0) and dist(3.0, 1.0) < 0.8, f"truth error={dist(3.0, 1.0):.2f} m, {G().get('reason')}")

# ---- 3. survey and SLAM ----
goto(0.0, -1.5); goto(0.0, 0.0)
pose0 = (truth["t"][0], truth["t"][1])
cmd("survey", length=3, width=2, spacing=1)
check("survey starts with a lawnmower path", G().get("mode") == "survey" and len(G().get("waypoints", [])) >= 5, f"{len(G().get('waypoints', []))} waypoints")
errs_map, errs_odom, track = [], [], []
def sample():
    if G().get("pose") and S.get("odom"):
        errs_map.append(math.hypot(G()["pose"][0] - truth["t"][0], G()["pose"][1] - truth["t"][1]))
        errs_odom.append(math.hypot(S["odom"]["x"] - truth["t"][0], S["odom"]["y"] - truth["t"][1])); track.append(truth["t"][:2])
    return G().get("mode") == "hold"
check("survey completes", wait(sample, 240), G().get("reason", ""))
spread = (max(p[0] for p in track) - min(p[0] for p in track), max(p[1] for p in track) - min(p[1] for p in track)) if track else (0, 0)
check("survey covered the requested area", spread[0] > 1.4 and spread[1] > 2.2, f"{spread[0]:.1f} x {spread[1]:.1f} m")
check("SLAM is running (map frame available)", G().get("slam") is True)
good = sum(world.wall_distance(x, y) < 0.3 for x, y in cells) / max(1, len(cells))
check("SLAM map has walls where the real walls are", len(cells) > 150 and good > 0.75, f"{len(cells)} occupied cells, {100*good:.0f}% within 0.3 m of a true surface")
mean = lambda v: sum(v) / max(1, len(v))
print(f"  info: position error during survey  odometry only mean {mean(errs_odom):.2f} m (max {max(errs_odom):.2f})  |  with SLAM mean {mean(errs_map):.2f} m (max {max(errs_map):.2f})")
check("position estimate stays within 1 m of truth", max(errs_map) < 1.0, f"max {max(errs_map):.2f} m")
if SHOT:
    prof = tempfile.mkdtemp()
    chrome = subprocess.Popen(["google-chrome", "--headless=new", "--disable-gpu", f"--user-data-dir={prof}", "--window-size=1600,1000", "--timeout=8000", f"--screenshot={SHOT}", BASE + "/"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    for _ in range(300):                                                # keep the stack serviced while the browser renders
        if chrome.poll() is not None: break
        state(); time.sleep(0.1)
    if chrome.poll() is None: os.killpg(chrome.pid, 9)
    spin(0.5); check("control screen renders in a browser", os.path.exists(SHOT) and os.path.getsize(SHOT) > 40000, f"{os.path.getsize(SHOT) if os.path.exists(SHOT) else 0} bytes")

# ---- 4. safety ----
goto(0.0, 5.0)
cmd("goto", x=0.0, y=12.0)                                            # beyond the north wall at y = 8
check("stops in front of an obstacle", wait(lambda: G().get("blocked") is True, 40), f"nearest={G().get('nearest')}")
run_for(4); check("did not hit the wall", truth["t"][1] < 7.7, f"y={truth['t'][1]:.2f} (wall at 8.0)")
cmd("stop"); run_for(2); check("STOP holds position", G().get("mode") == "hold" and not G().get("blocked"))
sx, sy = truth["t"][0], truth["t"][1]; run_for(4); check("vehicle stays put after STOP", dist(sx, sy) < 0.35, f"drift={dist(sx, sy):.2f} m")
cmd("goto", x=-1.5, y=0.0); run_for(3); fault.publish(String(data="dvl_off"))
check("DVL loss stops the mission and holds depth only", wait(lambda: "DVL lost" in G().get("reason", "") and S["dvl"]["valid"] is False, 10), G().get("reason", ""))
fault.publish(String(data="dvl_on")); check("DVL recovers", wait(lambda: S["dvl"]["valid"] is True, 8))
cmd("cancel"); run_for(2)
cmd("goto", x=-1.5, y=0.0); t0 = time.time()
while time.time() - t0 < 8: spin(0.2)                                 # no screen requests: the operator screen is "lost"
state(); check("losing the operator screen makes it hold", G().get("mode") == "hold" and "screen" in G().get("reason", ""), G().get("reason", ""))
cmd("return"); check("return home", wait(lambda: G().get("mode") == "hold", 90) and dist(0, 0) < 0.8, f"error={dist(0, 0):.2f} m")
cmd("disarm"); check("disarm from the screen", wait(lambda: V().get("armed") is False, 10))
bad = [r for r in results if not r[1]]
print(f"\nRESULT: {len(results)-len(bad)}/{len(results)} checks passed" + (f"; FAILED: {[b[0] for b in bad]}" if bad else ""))
rclpy.shutdown()
