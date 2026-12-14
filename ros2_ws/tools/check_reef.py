"""Height hold and photo map on the simulated reef (bottom 10 m deep, rising to 5 m). Run with tools/run_reef_check.sh [screenshot.png]"""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE, "check_uuv_nav.py")).read().split("# ---- the pool")[0])      # the same screen-driving helpers

def floor_depth(x): return 10.0 - 5.0 * min(1.0, max(0.0, x / 10.0))
heights = []
def watch():
    heights.append(floor_depth(truth["t"][0]) - truth["t"][2])
    return False

check("control screen answers", wait(lambda: V().get("link") is True, 90))
check("position, DVL and cameras ready", wait(lambda: V().get("has_position") and G().get("pose") and S["dvl"]["valid"], 60))
wait(lambda: "t" in truth, 10)
cmd("arm"); check("arm", wait(lambda: V().get("armed"), 40))
cmd("depth", value=2.0); check("dives to 2 m", wait(lambda: abs(truth["t"][2] - 2.0) < 0.3, 60), f"{truth['t'][2]:.2f}")
cmd("altitude", value=1.5)
check("height hold goes down to 1.5 m above a 10 m bottom", wait(lambda: abs(floor_depth(truth["t"][0]) - truth["t"][2] - 1.7) < 0.4, 90), f"depth {truth['t'][2]:.2f} m {G().get('message', '')}")
cmd("survey", length=3.0, width=2.0, spacing=1.0); wait(lambda: G().get("mode") == "survey", 4)
check("survey for the photo map finishes", wait(lambda: watch() or G().get("mode") == "hold", 150))
heights.clear()
cmd("goto", x=12.0, y=0.0); accepted = wait(lambda: G().get("mode") == "goto", 5)
check("a click beyond the mapped patch is accepted", accepted, G().get("message", ""))
check("reaches the shallow end", wait(lambda: watch() or G().get("mode") == "hold", 200) and dist(12, 0) < 1.0, f"error {dist(12, 0):.2f} m")
wait(watch, 8)
check("stays over the rising bottom without touching it", heights and min(heights) > 0.6 and max(heights) < 3.5, f"height {min(heights):.2f} to {max(heights):.2f} m")
check("is now near 5 m deep bottom at 1.5 m height", abs(floor_depth(truth["t"][0]) - truth["t"][2] - 1.7) < 0.5, f"depth {truth['t'][2]:.2f} m")
cmd("altitude", value=None); cmd("depth", value=30.0); run_for(30)
low = floor_depth(truth["t"][0]) - truth["t"][2]
check("asked for 30 m depth: stops above the bottom", low > 0.3, f"{low:.2f} m above the bottom")
cmd("depth", value=3.0); check("and climbs back", wait(lambda: abs(truth["t"][2] - 3.0) < 0.4, 200), f"depth {truth['t'][2]:.2f}")
png = None
try: png = get("/mosaic.png")
except Exception: pass
check("photo map was stitched", png and len(png) > 200000, f"{len(png or b'')//1024} kB")
if SHOT:
    open(SHOT + ".mosaic.png", "wb").write(png or b"")
    prof = tempfile.mkdtemp()
    chrome = subprocess.Popen(["google-chrome", "--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", f"--user-data-dir={prof}",
                               "--window-size=1700,950", "--virtual-time-budget=20000", f"--screenshot={SHOT}", BASE + "/"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    for _ in range(900):
        if chrome.poll() is not None: break
        state(); time.sleep(0.1)
    if chrome.poll() is None: os.killpg(chrome.pid, 9)
cmd("stop"); cmd("disarm")
bad = [x for x in results if not x[1]]
print(f"\nRESULT: {len(results)-len(bad)}/{len(results)} checks passed" + (f"; FAILED: {[b[0] for b in bad]}" if bad else ""))
rclpy.shutdown()
