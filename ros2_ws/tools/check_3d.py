"""3D check in UUV Simulator: scan, compare the 3D map with the real pool, then travel to points at chosen depths.
Run with tools/run_3d_check.sh [screenshot.png]"""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE, "check_uuv_nav.py")).read().split("# ---- the pool")[0])      # the same screen-driving helpers

# amrov_pool.world: (centre, size) of every solid thing, z up
BOXES = [((3, 2, -2), (0.5, 0.5, 4)), ((-2.5, -2, -3.25), (1.2, 0.8, 1.5)), ((2.5, -3, -2), (0.3, 0.3, 4))]
def surface_distance(p):
    d = min(abs(6.0 - abs(p[0])), abs(6.0 - abs(p[1])), abs(p[2] + 4.0))
    for c, s in BOXES:
        q = [abs(p[i] - c[i]) - s[i] / 2 for i in range(3)]
        d = min(d, math.hypot(*[max(v, 0) for v in q]) if max(q) > 0 else -max(q))
    return d
def touching(x, y, depth):
    if abs(x) > 6 - 0.29 or abs(y) > 6 - 0.29 or depth > 4.0 - 0.127: return True
    return any(all(abs(p - c[i]) < s[i] / 2 + (0.29 if i < 2 else 0.127) for i, p in enumerate((x, y, -depth))) for c, s in BOXES)
def grid(): return S.get("map3d") or {"res": 0.1, "zres": 0.2, "col": [], "floor": []}

check("control screen answers", wait(lambda: V().get("link") is True, 90))
check("position, DVL and camera ready", wait(lambda: V().get("has_position") and G().get("pose") and S["dvl"]["valid"] and get("/camera.jpg")[:2] == b"\xff\xd8", 60))
wait(lambda: "t" in truth, 10)
cmd("arm"); check("arm", wait(lambda: V().get("armed"), 40))
cmd("depth", value=1.5); check("dives to 1.5 m", wait(lambda: abs(truth["t"][2] - 1.5) < 0.25, 60), f"{truth['t'][2]:.2f}")
t0 = time.time(); cmd("scan"); check("3D scan starts", wait(lambda: G().get("mode") == "scan", 5), G().get("message", ""))
check("3D scan finishes", wait(lambda: G().get("mode") == "hold", 420), f"{time.time()-t0:.0f} s, {G().get('reason')}")
wait(lambda: abs(truth["t"][2] - 1.5) < 0.3, 60)
m = grid(); r, zr = m["res"], m["zres"]
pts = [((c[0] + .5) * r, (c[1] + .5) * r, (k + .5) * zr, c[4:]) for c in m["col"] for k in range(c[2], c[3] + 1)]
good = sum(surface_distance(p[:3]) < 0.3 for p in pts) / max(1, len(pts))
layers = len({p[2] for p in pts})
check("3D map has many depth layers", len(pts) > 600 and layers >= 10, f"{len(pts)} cubes in {layers} layers")
check("cubes are where real surfaces are", good > 0.85, f"{100*good:.0f}% within 0.3 m")
block = [p for p in pts if abs(p[0] + 2.5) < 0.8 and abs(p[1] + 2) < 0.6 and p[2] < -2.4]
check("the low block on the floor is in the map", len(block) > 8, f"{len(block)} cubes")
painted = [p for p in pts if p[3][0] >= 0]
check("camera colours the cubes", len(painted) > 0.4 * len(pts), f"{100*len(painted)/max(1,len(pts)):.0f}% coloured")
pillar = [p[3] for p in painted if abs(p[0] - 3) < 0.4 and abs(p[1] - 2) < 0.4]
orange = sum(c[0] > c[2] + 30 for c in pillar)
check("the orange pillar looks orange", pillar and orange > 0.5 * len(pillar), f"{orange} of {len(pillar)} pillar cubes")
floor = [f[2] for f in m["floor"]]
check("floor found from the DVL", floor and abs(sorted(floor)[len(floor)//2] + 4.0) < 0.25, f"{len(floor)} tiles, middle value {sorted(floor)[len(floor)//2] if floor else None}")

hits, sectors = [], set()
def travel3(name, x, y, depth, timeout=150):
    cmd("goto", x=x, y=y, depth=depth); wait(lambda: G().get("mode") == "goto", 4)
    legs, t0, before = list(G().get("waypoints", [])), time.time(), len(hits)
    def arrived():
        if G().get("mode") == "goto": sectors.add((S.get("sonar") or {}).get("sector_deg"))
        if touching(*truth["t"][:3]): hits.append((name, [round(v, 2) for v in truth["t"][:3]]))
        return G().get("mode") == "hold"
    done = wait(arrived, timeout); err, derr = dist(x, y), abs(truth["t"][2] - depth)
    check(name, done and err < 0.8 and derr < 0.4 and len(hits) == before,
          f"error {err:.2f} m flat, {derr:.2f} m depth, {time.time()-t0:.0f} s, route {[[round(v,1) for v in w] for w in legs]} {hits[before:before+1]} {G().get('message','')}")

travel3("goes down beside the block", -2.5, -3.6, 3.1)
travel3("gets past the block without touching it", -2.5, -0.4, 3.1)
travel3("climbs while travelling", 4.0, 3.2, 0.8)
travel3("comes back at mid depth", 0.0, 0.0, 2.0)
cmd("goto", x=0.0, y=-4.0, depth=6.0); msg = G().get("message", "")
wait(lambda: G().get("mode") == "hold", 90)
check("a depth under the floor is limited", truth["t"][2] < 3.75, f"depth {truth['t'][2]:.2f}; {msg}")
travel3("back up to 1.5 m at home", 0.0, 0.0, 1.5)
check("sonar narrows while travelling", 120 in sectors, f"sectors used: {sorted(s for s in sectors if s)}")
check("sonar looks all round when holding", wait(lambda: (S.get("sonar") or {}).get("sector_deg") == 360, 10))
travel3("lines up facing the east wall", 3.0, -1.0, 1.5)
near, braked = 9.0, False
end = time.time() + 20
while time.time() < end:                                           # hold the forward key down
    post("/manual", dict(surge=0.5)); state()
    near, braked = min(near, 6.0 - truth["t"][0]), braked or bool(G().get("guarding"))
check("obstacle guard stops hand driving before the wall", near > 0.45 and near < 2.0 and braked, f"closest {near:.2f} m from the wall")
if SHOT:
    prof = tempfile.mkdtemp()
    cmd("goto", x=-3.5, y=2.5, depth=2.0)
    chrome = subprocess.Popen(["google-chrome", "--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", f"--user-data-dir={prof}",
                               "--window-size=1700,950", "--virtual-time-budget=15000", f"--screenshot={SHOT}", BASE + "/"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    for _ in range(600):
        if chrome.poll() is not None: break
        state(); time.sleep(0.1)
    if chrome.poll() is None: os.killpg(chrome.pid, 9)
    open(SHOT + ".json", "w").write(get("/state?beam=999999999&map=999999999").decode())
cmd("stop"); cmd("disarm")
bad = [x for x in results if not x[1]]
print(f"\nRESULT: {len(results)-len(bad)}/{len(results)} checks passed" + (f"; FAILED: {[b[0] for b in bad]}" if bad else ""))
rclpy.shutdown()
