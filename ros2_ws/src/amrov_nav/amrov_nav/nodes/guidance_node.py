"""Semi-autonomy node. Position = SLAM-corrected (TF map->base_link) when available, else the autopilot's odometry.
In: /amrov/ui_cmd (JSON actions from the GUI), /amrov/manual (operator axes). Out: /amrov/cmd_vel, /amrov/fc_cmd, /amrov/guidance."""
import json
import math
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener
from amrov_nav import frames
from amrov_nav.guidance import Guidance
from amrov_nav.nodes.util import jmsg, now_s, run


class GuidanceNode(Node):
    def __init__(self):
        super().__init__("guidance_node")
        self.use_slam = self.declare_parameter("use_slam", True).value
        self.g = Guidance(speed=self.declare_parameter("speed", 0.45).value)
        self.odom, self.odom_t, self.veh, self.veh_t, self.dvl_ok_t = None, 0.0, {}, 0.0, 0.0
        self.manual, self.manual_t, self.ui_t, self.points, self.msg = None, 0.0, 0.0, [], ""
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, "/amrov/odom", self.on_odom, 10)
        self.create_subscription(String, "/amrov/vehicle", self.on_vehicle, 10)
        self.create_subscription(String, "/amrov/dvl", self.on_dvl, 10)
        self.create_subscription(Float32MultiArray, "/amrov/sonar/points", lambda m: setattr(self, "points", list(zip(m.data[::2], m.data[1::2]))), 10)
        self.create_subscription(Twist, "/amrov/manual", self.on_manual, 10)
        self.create_subscription(String, "/amrov/ui_cmd", self.on_ui, 10)
        self.p_cmd, self.p_fc = self.create_publisher(Twist, "/amrov/cmd_vel", 10), self.create_publisher(String, "/amrov/fc_cmd", 10)
        self.p_state = self.create_publisher(String, "/amrov/guidance", 10)
        self.n = 0
        self.create_timer(0.05, self.tick)

    def on_odom(self, o):
        self.odom, self.odom_t = o, now_s(self)

    def on_vehicle(self, m):
        self.veh, self.veh_t = json.loads(m.data), now_s(self)

    def on_dvl(self, m):
        if json.loads(m.data).get("valid"):
            self.dvl_ok_t = now_s(self)

    def on_manual(self, t):
        self.manual = dict(surge=t.linear.x, sway=t.linear.y, heave=t.linear.z, yaw=t.angular.z)
        self.manual_t = self.ui_t = now_s(self)

    def odom_pose(self):
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        return (p.x, p.y, frames.yaw_from_quat(q.x, q.y, q.z, q.w)), -p.z

    def map_to_odom(self):
        if not self.use_slam:
            return None
        try:
            t = self.tf.lookup_transform("map", "odom", Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, frames.yaw_from_quat(q.x, q.y, q.z, q.w)

    @staticmethod
    def apply(tf, x, y):
        c, s = math.cos(tf[2]), math.sin(tf[2])
        return tf[0] + c * x - s * y, tf[1] + s * x + c * y

    def current(self):
        """(pose in the map frame, depth, map->odom or None)"""
        pose, depth = self.odom_pose()
        m = self.map_to_odom()
        if m:
            x, y = self.apply(m, pose[0], pose[1])
            pose = (x, y, frames.wrap(pose[2] + m[2]))
        return pose, depth, m

    def fc(self, **d):
        self.p_fc.publish(jmsg(d))

    def ready(self):
        now = now_s(self)
        if not self.veh.get("link") or now - self.veh_t > 2:
            return "no autopilot link"
        if not self.veh.get("armed"):
            return "arm the vehicle first"
        if self.odom is None or now - self.odom_t > 1.0:
            return "no position estimate"
        if now - self.dvl_ok_t > 2.0:
            return "DVL has no bottom lock"
        return ""

    def on_ui(self, msg):
        d = json.loads(msg.data)
        a = d.get("action")
        self.ui_t = now_s(self)
        self.msg = ""
        if a == "heartbeat":
            return
        if a in ("arm", "disarm"):
            self.g.cancel()
            self.fc(arm=(a == "arm"))
        elif a == "mode":
            self.g.cancel()
            self.fc(mode={"manual": "MANUAL", "depth_hold": "ALT_HOLD"}.get(d.get("value"), "ALT_HOLD"))
        elif a == "cancel":
            self.g.cancel("cancelled by operator")
        elif a == "resume":
            self.g.resume()
        elif a == "depth":
            if self.g.mode != "idle":
                self.g.set_depth(float(d["value"]))
            else:
                why = self.ready()
                if why:
                    self.msg = why
                    return
                pose, depth, _ = self.current()
                self.fc(mode="ALT_HOLD")
                self.g.hold(pose, float(d["value"]))
        elif a in ("hold", "stop", "goto", "survey", "return"):
            why = self.ready()
            if why:
                self.msg = why
                return
            pose, depth, _ = self.current()
            target = self.g.depth_target if self.g.mode != "idle" else depth
            self.fc(mode="ALT_HOLD")
            if a in ("hold", "stop"):
                self.g.hold(pose, target)
            elif a == "goto":
                self.g.goto(pose, target, float(d["x"]), float(d["y"]))
            elif a == "survey":
                self.g.survey(pose, target, min(30.0, max(1.0, float(d.get("length", 3)))), min(30.0, max(0.5, float(d.get("width", 2)))), min(10.0, max(0.3, float(d.get("spacing", 1)))))
            else:
                self.g.go_home(pose, target)

    def tick(self):
        self.n += 1
        now = now_s(self)
        manual = self.manual if now - self.manual_t < 0.4 else None
        pose, depth, m, axes, src = None, None, None, None, "none"
        if self.odom is not None:
            pose, depth, m = self.current()
        if self.g.mode != "idle":                                    # failsafes
            why = self.ready()
            if why and why != "DVL has no bottom lock":
                self.g.cancel(why)
            elif why and not (self.g.mode == "hold" and self.g.reason == "DVL lost: holding depth only"):
                self.g.reason = "DVL lost: holding depth only"
                self.g.mode, self.g.paused = "hold", True
            elif now - self.ui_t > 5.0 and self.g.mode != "hold":
                self.g.hold(pose, self.g.depth_target, reason="operator screen lost: holding position")
        if pose is not None:
            vel = (self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y)
            pts = [self.apply(m, px, py) for px, py in self.points] if m else self.points
            axes, src = self.g.update(pose, vel, depth, manual, pts)
        elif manual:
            axes, src = manual, "operator"
        if axes is not None and (src != "none" or self.g.mode != "idle"):
            t = Twist()
            t.linear.x, t.linear.y, t.linear.z, t.angular.z = axes["surge"], axes["sway"], axes["heave"], axes["yaw"]
            self.p_cmd.publish(t)
        if self.n % 4 == 0:
            self.p_state.publish(jmsg(dict(
                mode=self.g.mode, paused=self.g.paused, blocked=self.g.blocked, reason=self.g.reason, message=self.msg, source=src,
                waypoints=self.g.wps, index=self.g.i, depth_target=self.g.depth_target, nearest=self.g.nearest,
                slam=m is not None, map_to_odom=m, pose=None if pose is None else [pose[0], pose[1], pose[2]], depth=depth)))


def main():
    run(GuidanceNode)
