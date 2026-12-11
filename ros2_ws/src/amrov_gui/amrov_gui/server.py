"""AMROV control screen: one web page for status, camera, sonar, map and all control. http://127.0.0.1:8080
Bound to this computer only by default; `host:=0.0.0.0` exposes ARM and drive controls to everyone on the network (no password)."""
import collections
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from amrov_msgs.msg import SonarBeam


class Gui(Node):
    def __init__(self):
        super().__init__("amrov_gui")
        self.host = self.declare_parameter("host", "127.0.0.1").value
        self.port = self.declare_parameter("port", 8080).value
        self.web = os.path.join(get_package_share_directory("amrov_gui"), "web")
        self.lock = threading.Lock()
        self.data = {"vehicle": {}, "dvl": {}, "guidance": {}, "odom": None}
        self.beams, self.seq, self.jpeg, self.map, self.map_v, self.last_hb = collections.deque(maxlen=400), 0, None, [], 0, 0.0
        sub = self.create_subscription
        sub(String, "/amrov/vehicle", lambda m: self.put("vehicle", json.loads(m.data)), 10)
        sub(String, "/amrov/dvl", lambda m: self.put("dvl", json.loads(m.data)), 10)
        sub(String, "/amrov/guidance", lambda m: self.put("guidance", json.loads(m.data)), 10)
        sub(Odometry, "/amrov/odom", self.on_odom, 10)
        sub(SonarBeam, "/amrov/sonar/beam", self.on_beam, 100)
        sub(CompressedImage, "/amrov/camera/compressed", lambda m: setattr(self, "jpeg", bytes(m.data)), 2)
        sub(OccupancyGrid, "/map", self.on_map, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.p_cmd = self.create_publisher(String, "/amrov/ui_cmd", 10)
        self.p_man = self.create_publisher(Twist, "/amrov/manual", 10)
        self.p_sonar = self.create_publisher(String, "/amrov/sonar/config", 10)
        self.httpd = ThreadingHTTPServer((self.host, self.port), self.handler())
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.get_logger().info(f"AMROV screen: http://{self.host}:{self.port}")

    def put(self, k, v):
        with self.lock:
            self.data[k] = v

    def on_odom(self, o):
        p, q, v = o.pose.pose.position, o.pose.pose.orientation, o.twist.twist.linear
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.put("odom", dict(x=p.x, y=p.y, depth=-p.z, yaw=yaw, forward=v.x, left=v.y, up=v.z))

    def on_beam(self, b):
        with self.lock:
            self.seq += 1
            self.beams.append((self.seq, round(b.bearing, 3), round(b.range, 2), round(b.range_max, 1), list(b.intensities[::5])))

    def on_map(self, m):
        w, res, ox, oy = m.info.width, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        cells = [(round(ox + (i % w + 0.5) * res, 2), round(oy + (i // w + 0.5) * res, 2)) for i, v in enumerate(m.data) if v > 50]
        with self.lock:
            self.map, self.map_v = cells, self.map_v + 1

    def state(self, since_beam, since_map):
        if time.time() - self.last_hb > 1.0:                          # tells guidance that an operator screen is open
            self.last_hb = time.time()
            self.p_cmd.publish(String(data='{"action": "heartbeat"}'))
        with self.lock:
            out = dict(self.data, beam_seq=self.seq, beams=[b[1:] for b in self.beams if b[0] > since_beam], map_version=self.map_v)
            if self.map_v != since_map:
                out["map"] = self.map
        return out

    def command(self, path, d):
        if path == "/cmd":
            self.p_cmd.publish(String(data=json.dumps(d)))
        elif path == "/sonar":
            self.p_sonar.publish(String(data=json.dumps(d)))
        elif path == "/manual":
            t = Twist()
            c = lambda k: float(max(-1.0, min(1.0, float(d.get(k, 0.0)))))
            t.linear.x, t.linear.y, t.linear.z, t.angular.z = c("surge"), c("sway"), c("heave"), c("yaw")
            self.p_man.publish(t)
        else:
            return False
        return True

    def handler(self):
        node = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send(self, code, body, ctype):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def allowed(self):
                """Reject DNS-rebinding when local only: the Host header must be this machine."""
                return node.host == "0.0.0.0" or self.headers.get("Host", "").split(":")[0] in ("127.0.0.1", "localhost", node.host)

            def do_GET(self):
                u = urlparse(self.path)
                if not self.allowed():
                    return self.send(403, b"forbidden", "text/plain")
                if u.path == "/":
                    with open(os.path.join(node.web, "index.html"), "rb") as f:
                        return self.send(200, f.read(), "text/html; charset=utf-8")
                if u.path == "/state":
                    q = parse_qs(u.query)
                    n = lambda k: int(q.get(k, ["0"])[0])
                    return self.send(200, json.dumps(node.state(n("beam"), n("map"))).encode(), "application/json")
                if u.path == "/camera.jpg" and node.jpeg:
                    return self.send(200, node.jpeg, "image/jpeg")
                self.send(404, b"not found", "text/plain")

            def do_POST(self):
                # requiring application/json blocks cross-site form posts from other web pages
                if not self.allowed() or "application/json" not in self.headers.get("Content-Type", ""):
                    return self.send(403, b"forbidden", "text/plain")
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    d = json.loads(self.rfile.read(min(n, 4096)))
                    ok = node.command(self.path, d)
                except (ValueError, TypeError, KeyError):
                    return self.send(400, b"bad request", "text/plain")
                self.send(200 if ok else 404, b'{"ok": true}' if ok else b"not found", "application/json")

        return H


def main():
    rclpy.init()
    node = Gui()
    try:
        rclpy.spin(node)
    except Exception:
        if rclpy.ok():
            raise
    except KeyboardInterrupt:
        pass
    finally:
        node.httpd.shutdown()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
