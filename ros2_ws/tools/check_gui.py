"""Operates every page of the control screen in a hidden Chrome, against the UUV simulator, and checks what the vehicle really did.
Screenshots go to AMROV/demo/new_screen/.   tools/run_gui_check.sh"""
import base64, fcntl, json, math, os, select, shutil, subprocess, tempfile, time, urllib.request, urllib.error
import cv2
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

BASE = "http://127.0.0.1:%s" % os.environ.get("AMROV_GUI_PORT", "8081")
SHOTS = os.path.join(os.environ["AMROV_ROOT"], "demo", "new_screen")
DATA = os.environ["AMROV_DATA_DIR"]
os.makedirs(SHOTS, exist_ok=True)


class Browser:
    def __init__(self):
        r_in, w_in = os.pipe()
        r_out, w_out = os.pipe()
        r_in, w_out = fcntl.fcntl(r_in, fcntl.F_DUPFD, 20), fcntl.fcntl(w_out, fcntl.F_DUPFD, 20)
        def wire():
            os.dup2(r_in, 3); os.dup2(w_out, 4)
        self.profile = tempfile.mkdtemp()
        self.p = subprocess.Popen(["google-chrome", "--headless=new", "--remote-debugging-pipe", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
                                   "--ignore-gpu-blocklist", "--no-first-run", f"--user-data-dir={self.profile}", "about:blank"],
                                  preexec_fn=wire, close_fds=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        os.close(r_in); os.close(w_out)
        self.w, self.r, self.buf, self.n, self.session, self.errors = w_in, r_out, b"", 0, None, []
        target = self.call("Target.createTarget", url="about:blank")["targetId"]
        self.session = self.call("Target.attachToTarget", targetId=target, flatten=True)["sessionId"]
        for domain in ("Page", "Runtime", "Log"):
            self.call(domain + ".enable")

    def event(self, d):
        m, p = d.get("method"), d.get("params", {})
        if m == "Runtime.exceptionThrown":
            e = p["exceptionDetails"]
            self.errors.append(e.get("exception", {}).get("description", e.get("text", "?"))[:200])
        elif m == "Runtime.consoleAPICalled" and p.get("type") == "error":
            self.errors.append(" ".join(str(a.get("description", a.get("value"))) for a in p["args"])[:200])
        elif m == "Log.entryAdded" and p["entry"]["level"] == "error" and "/down.jpg" not in p["entry"].get("url", "") and "/camera.jpg" not in p["entry"].get("url", ""):
            self.errors.append(f"{p['entry']['text']} {p['entry'].get('url', '')}"[:200])

    def read(self, wait, want=None):
        end = time.time() + wait
        while True:
            while b"\0" in self.buf:
                one, self.buf = self.buf.split(b"\0", 1)
                d = json.loads(one)
                if want is not None and d.get("id") == want:
                    if "error" in d:
                        raise RuntimeError(d["error"])
                    return d.get("result", {})
                self.event(d)
            left = end - time.time()
            if left <= 0:
                if want is not None:
                    raise TimeoutError("browser did not answer")
                return
            if select.select([self.r], [], [], min(left, 0.5))[0]:
                self.buf += os.read(self.r, 1 << 20)

    def call(self, method, **params):
        self.n += 1
        msg = dict(id=self.n, method=method, params=params)
        if self.session:
            msg["sessionId"] = self.session
        os.write(self.w, json.dumps(msg).encode() + b"\0")
        return self.read(60, self.n)

    def js(self, expression):
        r = self.call("Runtime.evaluate", expression=expression, returnByValue=True, awaitPromise=True)
        if "exceptionDetails" in r:
            raise RuntimeError(f"{expression[:80]}: {r['exceptionDetails'].get('exception', {}).get('description', '')[:200]}")
        return r.get("result", {}).get("value")

    def close(self):
        self.p.kill(); self.p.wait()
        shutil.rmtree(self.profile, ignore_errors=True)


class Sim(Node):
    def __init__(self):
        super().__init__("gui_check")
        self.truth = None
        self.create_subscription(Odometry, "/amrov/sim/truth", self.on_truth, 10)

    def on_truth(self, o):
        p, q = o.pose.pose.position, o.pose.pose.orientation
        self.truth = (p.x, p.y, -p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


rclpy.init()
sim, web, results, S = Sim(), Browser(), [], {}


def get(path):
    return urllib.request.urlopen(BASE + path, timeout=10).read()


def state():
    S.update(json.loads(get("/state?beam=999999999&map=999999999&mos=999999999&ev=999999999")))
    return S


def pause(seconds):
    end = time.time() + seconds
    while time.time() < end:
        for _ in range(20):
            rclpy.spin_once(sim, timeout_sec=0.0)
        web.read(0.2)


def until(condition, timeout):
    end = time.time() + timeout
    while time.time() < end:
        pause(0.3)
        try:
            state()
            if condition():
                return True
        except (KeyError, TypeError, IndexError, OSError):
            pass
    return False


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {detail}", flush=True)


G = lambda: S.get("guidance") or {}
V = lambda: S.get("vehicle") or {}


def click_at(x, y):
    for kind in ("mouseMoved", "mousePressed", "mouseReleased"):
        web.call("Input.dispatchMouseEvent", type=kind, x=x, y=y, button="left", clickCount=1)
    pause(0.4)


def rect(selector):
    r = web.js(f"(()=>{{const e={selector};if(!e)return null;e.scrollIntoView({{block:'nearest'}});const r=e.getBoundingClientRect();return[r.left,r.top,r.width,r.height]}})()")
    if not r or r[2] <= 0:
        raise RuntimeError("not on screen: " + selector)
    return r


def click(selector):
    x, y, w, h = rect(selector)
    click_at(x + w / 2, y + h / 2)


button = lambda text: f"[...document.querySelectorAll('.page.on button, header button, nav button')].find(b=>b.textContent.trim()==={json.dumps(text)}&&b.offsetParent)"
byid = lambda i: f"document.getElementById({json.dumps(i)})"
press = lambda text: click(button(text))


def set_value(ident, value, event="change"):
    web.js(f"(()=>{{const e={byid(ident)};e.value={json.dumps(str(value))};e.dispatchEvent(new Event('{event}',{{bubbles:true}}))}})()")
    pause(0.3)


def goto_page(name):
    click(f"document.querySelector('#nav button[data-page={name}]')")
    pause(1.0)


def shot(name):
    png = base64.b64decode(web.call("Page.captureScreenshot", format="png")["data"])
    open(os.path.join(SHOTS, name + ".png"), "wb").write(png)


def size(w, h):
    web.call("Emulation.setDeviceMetricsOverride", width=w, height=h, deviceScaleFactor=1, mobile=False)


def drag_hold(ident, dx, dy, seconds):
    x, y, w, h = rect(byid(ident))
    cx, cy = x + w / 2, y + h / 2
    web.call("Input.dispatchMouseEvent", type="mousePressed", x=cx, y=cy, button="left", clickCount=1)
    web.call("Input.dispatchMouseEvent", type="mouseMoved", x=cx + dx * w, y=cy + dy * h, button="left", buttons=1)
    pause(seconds)
    web.call("Input.dispatchMouseEvent", type="mouseReleased", x=cx + dx * w, y=cy + dy * h, button="left", clickCount=1)


def map_point(x, y, depth):
    p = web.js(f"(()=>{{const s=project([{x},{y},{-depth}]);if(!s)return null;const r=cv.getBoundingClientRect();return[r.left+s[0],r.top+s[1],s[0]>0&&s[1]>0&&s[0]<r.width&&s[1]<r.height]}})()")
    if not p or not p[2]:
        raise RuntimeError(f"point {x},{y} not on the map")
    click_at(p[0], p[1])


def angle_diff(a, b):
    return abs((a - b + 180) % 360 - 180)


compass = lambda: (90 - math.degrees(sim.truth[3])) % 360


def run():
    size(1600, 900)
    web.call("Page.navigate", url=BASE + "/")
    check("vehicle, position and DVL reach the screen", until(lambda: V().get("has_position") and G().get("pose") and S["dvl"]["valid"] and sim.truth, 150))
    web.js("window.confirm=()=>true")
    pause(4)

    goto_page("pilot")
    press("Arm")
    check("Arm", until(lambda: V().get("armed"), 40))
    set_value("dep", 1.5)
    click(byid("depgo"))
    check("Depth Go 1.5 m", until(lambda: abs(sim.truth[2] - 1.5) < 0.25, 60), f"true depth {sim.truth[2]:.2f}")
    pause(3)
    start = sim.truth
    set_value("gain", 60, "input")
    drag_hold("stickL", 0, -0.45, 3.0)
    moved = math.hypot(sim.truth[0] - start[0], sim.truth[1] - start[1])
    check("on-screen stick drives forward", moved > 0.3, f"moved {moved:.2f} m")
    pause(4)
    rest = sim.truth
    pause(2)
    check("letting go of the stick stops the drive", math.hypot(sim.truth[0] - rest[0], sim.truth[1] - rest[1]) < 0.25, f"{math.hypot(sim.truth[0] - rest[0], sim.truth[1] - rest[1]):.2f} m in 2 s")
    click(button("Resume")) if web.js(f"!!({button('Resume')})") else None
    before = compass()
    press("90° ⟳")
    check("turn 90° right", until(lambda: angle_diff(compass(), before + 90) < 12, 30), f"{before:.0f}° -> {compass():.0f}°")
    x, y, w, h = rect(byid("compass"))
    click_at(x + w * 0.9, y + h / 2)                                     # east on the dial
    check("click the compass to face east", until(lambda: angle_diff(compass(), 90) < 12, 30), f"heading {compass():.0f}°")
    start = sim.truth
    set_value("stepm", 1)
    press("▲ forward")
    until(lambda: G().get("mode") == "goto", 5)
    ok = until(lambda: G().get("mode") == "hold", 45)
    d = math.hypot(sim.truth[0] - start[0], sim.truth[1] - start[1])
    check("step 1 m forward", ok and 0.6 < d < 1.5, f"moved {d:.2f} m")
    set_value("lights", 50, "input")
    check("lights 50 % reaches output 9", until(lambda: abs(V()["aux"]["9"] - 1500) < 10, 8), str(V().get("aux", {}).get("9")))
    set_value("tilt", 45, "input")
    check("camera tilt reaches output 10", until(lambda: abs(V()["aux"]["10"] - 1900) < 10, 8), str(V().get("aux", {}).get("10")))
    x, y, w, h = rect(button("Hold to open"))
    web.call("Input.dispatchMouseEvent", type="mousePressed", x=x + w / 2, y=y + h / 2, button="left", clickCount=1)
    held = until(lambda: abs(V()["aux"]["11"] - 1900) < 10, 6)
    web.call("Input.dispatchMouseEvent", type="mouseReleased", x=x + w / 2, y=y + h / 2, button="left", clickCount=1)
    check("gripper moves while held, stops when let go", held and until(lambda: abs(V()["aux"]["11"] - 1500) < 10, 6), str(V().get("aux", {}).get("11")))
    press("Position hold")
    check("flight mode: position hold", until(lambda: V().get("mode") == "POSHOLD", 8), V().get("mode"))
    press("Depth hold")
    check("flight mode: depth hold", until(lambda: V().get("mode") == "ALT_HOLD", 8), V().get("mode"))
    pause(1.5)
    shot("02_pilot")

    press("Record video")
    goto_page("data")
    press("Start telemetry log")
    check("recording indicators on", until(lambda: S["record"]["log"] and S["record"]["video"], 8))
    goto_page("navigate")
    press("3D scan here")
    until(lambda: G().get("mode") == "scan", 8)
    check("3D scan from the Navigate page", until(lambda: G().get("mode") == "hold", 420))
    pause(3)
    press("Add waypoint")
    set_value("tdep", 1.5, "input")
    web.js("depthTouched=true;camTouched=true;cam.az=-Math.PI/2;cam.el=1.3;cam.d=15;cam.t=[0,0,-1.5];dirty=true")
    pause(1)
    wanted = [(-2.0, 1.5), (0.5, 3.0), (-3.0, -2.5)]
    for x, y in wanted:
        map_point(x, y, 1.5)
    points = web.js("Mission.points.map(p=>[p.x,p.y,p.depth])")
    check("three waypoints added by clicking the map", len(points) == 3 and all(math.hypot(p[0] - w[0], p[1] - w[1]) < 0.3 for p, w in zip(points, wanted)), str(points))
    set_value("mname", "check mission")
    press("Save")
    check("mission saved", until(lambda: os.path.isfile(os.path.join(DATA, "check mission.json")), 8))
    press("Clear")
    pause(0.5)
    set_value("mfiles", "check mission.json")
    press("Load")
    check("mission loaded back", web.js("Mission.points.length") == 3)
    press("▶ Start mission")
    seen = []
    until(lambda: G().get("mission"), 6)
    pause(6)
    shot("03_navigate_mission")
    done = until(lambda: seen.append((G().get("mission") or {}).get("i")) or G().get("mission") is None, 300)
    d = math.hypot(sim.truth[0] - wanted[-1][0], sim.truth[1] - wanted[-1][1])
    check("mission visits all three points in order", done and {0, 1, 2} <= set(seen) and d < 0.9 and G().get("reason") == "mission complete", f"ends {d:.2f} m from the last point")
    press("Clear")
    press("Survey area")
    map_point(-1.0, -1.0, 1.5)
    map_point(1.5, 1.0, 1.5)
    n = web.js("Mission.points.length")
    check("two clicks make survey lines", n >= 4, f"{n} points")
    press("Measure")
    map_point(-2.0, 0.0, 1.5)
    map_point(2.0, 0.0, 1.5)
    text = web.js("[...document.querySelectorAll('#labels span')].map(s=>s.textContent).join(' | ')")
    check("measuring between two clicks", any(f"{v:.2f} m" in text for v in [3.9, 3.95, 3.98, 3.99, 4.0, 4.01, 4.02, 4.05, 4.1]) or "4.0" in text or "3.9" in text, text[-60:])
    press("Go there")
    press("Start mission") if False else None
    shot("04_navigate_survey_plan")

    goto_page("sonar")
    set_value("rng", 20)
    check("sonar range set by hand", until(lambda: not S["sonar"]["auto"], 8))
    pause(8)
    check("sonar draws 20 m echoes", web.js("sonarMax") == 20 and web.js("beams.size") > 20, f"{web.js('beams.size')} bearings, {web.js('sonarMax')} m")
    shot("05_sonar")
    press("Save sonar picture")
    check("sonar picture saved", until(lambda: any(n.startswith("sonar_") for n in os.listdir(DATA)), 8))
    click(byid("sauto"))
    check("sonar back to automatic", until(lambda: S["sonar"]["auto"], 8))

    goto_page("photomap")
    pause(3)
    check("photo map tiles on the top view", web.js("[...tiles.values()].filter(t=>t.img).length") > 0, f"{web.js('tiles.size')} tiles")
    shot("06_photo_map")
    goto_page("dashboard")
    pause(3)
    shot("01_dashboard")
    goto_page("sensors")
    pause(4)
    rows = web.js("history_.length")
    check("sensor charts have history", rows > 100, f"{rows} points")
    shot("07_sensors")
    click(byid("astable"))
    check("charts also readable as a table", web.js("document.querySelectorAll('#readings tr').length") > 20)
    click(byid("astable"))

    goto_page("data")
    press("■ Stop telemetry log")
    press("■ Stop video")
    check("recording stopped", until(lambda: not S["record"]["log"] and not S["record"]["video"], 8))
    press("Front camera")
    press("3D map data")
    pause(1.5)
    files = json.loads(get("/files"))
    logs = [f for f in files if f["kind"] == "log"]
    lines = get("/file?name=" + logs[0]["name"]).decode().splitlines() if logs else []
    check("telemetry log holds the dive", len(lines) > 100 and lines[0].startswith("time,x_m"), f"{len(lines)} lines")
    videos = [f for f in files if f["kind"] == "video"]
    v = cv2.VideoCapture(os.path.join(DATA, videos[0]["name"])) if videos else None
    secs = v.get(cv2.CAP_PROP_FRAME_COUNT) / 10 if v else 0
    check("camera video plays", secs > 20, f"{secs:.0f} s")
    check("snapshots listed", any(f["name"].startswith("front_") for f in files) and any(f["kind"] == "3D map" for f in files))
    press("Refresh")
    pause(1.5)
    shot("08_data")
    count = len(json.loads(get("/files")))
    click("[...document.querySelectorAll('#files button')].find(b=>b.textContent==='Delete')")
    check("delete a file (after confirming)", until(lambda: len(json.loads(get("/files"))) == count - 1, 8))
    refused = 0
    for bad in ("../server.py", "%2e%2e%2f%2e%2e%2fetc%2fpasswd", "/etc/passwd"):
        try:
            get("/file?name=" + bad)
        except urllib.error.HTTPError as e:
            refused += e.code == 404
    check("files outside the data folder are refused", refused == 3)

    goto_page("settings")
    web.js("document.querySelector('#limits [name=speed]').value='0.4';document.querySelector('#limits .go').click()")
    web.js("document.querySelector('#guardform [name=keep]').value='0.7';document.querySelector('#guardform .go').click()")
    check("settings reach the vehicle", until(lambda: abs(G()["limits"]["speed"] - 0.4) < 1e-6 and abs(G()["limits"]["keep"] - 0.7) < 1e-6, 8), str(G().get("limits")))
    pause(1)
    shot("09_settings")

    goto_page("navigate")
    press("Return home")
    until(lambda: G().get("mode") == "return", 6)
    pause(3)
    web.call("Input.dispatchKeyEvent", type="keyDown", key=" ", code="Space", text=" ")
    web.call("Input.dispatchKeyEvent", type="keyUp", key=" ", code="Space")
    check("Space key stops and holds", until(lambda: G().get("mode") == "hold", 8), G().get("mode"))
    press("Disarm")
    check("Disarm", until(lambda: V().get("armed") is False, 10))

    for w, h in ((1366, 768), (1920, 1080)):
        size(w, h)
        for name in ("dashboard", "pilot"):
            goto_page(name)
            pause(1.5)
            shot(f"size_{w}_{name}")
        over = web.js("document.documentElement.scrollWidth>innerWidth")
        check(f"fits a {w}×{h} window without sideways scrolling", not over)
    check("no errors in the page", not web.errors, " | ".join(sorted(set(web.errors))[:4]))


try:
    run()
except Exception as e:
    check("check ran to the end", False, f"{type(e).__name__}: {e}"[:300])
    shot("failed_here")
    for line in sorted(set(web.errors))[:6]:
        print("   page error:", line)
finally:
    web.close()
    rclpy.shutdown()
    print(f"RESULT: {sum(results)}/{len(results)} checks passed", flush=True)
