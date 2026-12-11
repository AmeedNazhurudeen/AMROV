"""Semi-autonomy. Runs above ArduSub (which stabilises and holds depth in ALT_HOLD). Output: surge, sway(+left), heave(+up), yaw(+CCW)
in -1..1, sent as MAVLink MANUAL_CONTROL. The operator always has priority."""
import math
from .frames import wrap, world_to_body

ZERO = dict(surge=0.0, sway=0.0, heave=0.0, yaw=0.0)


def clamp(v, lim):
    return max(-lim, min(lim, v))


def lawnmower(x, y, yaw, length, width, spacing):
    """Survey waypoints starting at (x,y): legs along `yaw`, stepping to the left by `spacing` until `width` is covered."""
    n = max(1, int(math.floor(width / spacing + 1e-6)) + 1)
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for i in range(n):
        off = i * spacing
        a = (x - s * off, y + c * off)
        b = (a[0] + c * length, a[1] + s * length)
        pts += [a, b] if i % 2 == 0 else [b, a]
    return pts[1:]                                       # the first point is where the vehicle already is


def obstacle_limit(pose, target, points, half_width=0.35, stop=0.8, slow=1.8):
    """0..1 speed scale from sonar points lying in the corridor between the vehicle and the target."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    dist = math.hypot(dx, dy)
    if dist < 0.2:
        return 1.0, None
    ux, uy = dx / dist, dy / dist
    nearest = None
    for px, py in points:
        along = (px - pose[0]) * ux + (py - pose[1]) * uy
        if 0.0 < along < min(slow, dist + stop) and abs(-(px - pose[0]) * uy + (py - pose[1]) * ux) < half_width:
            nearest = along if nearest is None else min(nearest, along)
    if nearest is None:
        return 1.0, None
    return max(0.0, min(1.0, (nearest - stop) / (slow - stop))), nearest


class Guidance:
    def __init__(self, kp=0.55, kd=0.7, speed=0.45, tol=0.35, override=0.08, home=(0.0, 0.0)):
        self.kp, self.kd, self.speed, self.tol, self.override, self.home = kp, kd, speed, tol, override, home
        self.mode, self.paused, self.blocked, self.reason = "idle", False, False, ""
        self.wps, self.i, self.depth_target, self.yaw_target = [], 0, None, 0.0
        self.nearest = None

    # ---- operator actions ----
    def hold(self, pose, depth, reason=""):
        self.mode, self.wps, self.i, self.paused, self.blocked, self.reason = "hold", [(pose[0], pose[1])], 0, False, False, reason
        self.yaw_target, self.depth_target = pose[2], depth

    def goto(self, pose, depth, x, y, target_depth=None):
        self.hold(pose, depth if target_depth is None else target_depth)
        self.mode, self.wps = "goto", [(x, y)]

    def survey(self, pose, depth, length, width, spacing):
        self.hold(pose, depth)
        self.mode, self.wps = "survey", lawnmower(pose[0], pose[1], pose[2], length, width, spacing)

    def go_home(self, pose, depth):
        self.goto(pose, depth, *self.home)
        self.mode = "return"

    def cancel(self, reason=""):
        self.mode, self.wps, self.paused, self.blocked, self.reason = "idle", [], False, False, reason

    def resume(self):
        self.paused = False

    def set_depth(self, d):
        self.depth_target = max(0.0, d)

    # ---- control ----
    def update(self, pose, vel, depth, manual, points=()):
        """pose=(x,y,yaw) ENU, vel=(forward,left) m/s, depth m (+down), manual=dict of axes or None. Returns (axes, source)."""
        if manual is not None and max(abs(v) for v in manual.values()) > self.override:
            if self.mode != "idle":
                self.paused = True
            return dict(manual), "operator"
        if self.mode == "idle" or self.paused:
            return dict(ZERO), "none"
        out = dict(ZERO)
        # depth: ArduSub ALT_HOLD ignores throttle within its +-0.2 deadzone, so push outside it or stay neutral
        err = depth - (self.depth_target if self.depth_target is not None else depth)
        if abs(err) > 0.1:
            out["heave"] = math.copysign(min(0.65, 0.23 + 0.35 * abs(err)), err)
        tx, ty = self.wps[self.i]
        dx, dy = tx - pose[0], ty - pose[1]
        dist = math.hypot(dx, dy)
        travelling = self.mode in ("goto", "survey", "return")
        if travelling and dist < self.tol:
            if self.i + 1 < len(self.wps):
                self.i += 1
            else:
                self.hold(pose, self.depth_target, reason=f"{self.mode} complete")
                self.wps = [(tx, ty)]
            return out, "auto"
        limit, self.nearest = obstacle_limit(pose, (tx, ty), points) if travelling else (1.0, None)
        self.blocked = limit < 0.05
        if travelling and dist > 0.7:
            self.yaw_target = math.atan2(dy, dx)
        yerr = wrap(self.yaw_target - pose[2])
        if abs(yerr) > math.radians(3):
            out["yaw"] = clamp(0.9 * yerr + math.copysign(0.08, yerr), 0.5)
        ex, ey = world_to_body(dx, dy, pose[2])
        turning = travelling and dist > 0.7 and abs(yerr) > math.radians(25)
        out["surge"] = 0.0 if turning else clamp(self.kp * ex - self.kd * vel[0], self.speed) * (limit if ex > 0 else 1.0)
        out["sway"] = clamp(self.kp * ey - self.kd * vel[1], self.speed * 0.8)
        if self.blocked:
            out["surge"], out["sway"] = min(0.0, out["surge"]), 0.0
        return out, "auto"
