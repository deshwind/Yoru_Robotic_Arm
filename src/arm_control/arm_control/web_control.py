"""
web_control - control the arm's roll / pitch / yaw from a web browser.

    ros2 run arm_control web_control                    # then open http://localhost:8080
    ros2 run arm_control web_control --ros-args -p port:=9000

It is a normal ROS node with a tiny HTTP server inside (Python standard library
only, nothing to install). The browser never talks ROS directly:

    browser  --HTTP JSON-->  web_control  --JointTrajectory-->  arm_controller
    browser  <--HTTP JSON--  web_control  <--JointState-------  /joint_states

HTTP API (angles in DEGREES, distances in METRES, so it is easy to curl):
    GET  /api/state    current joints + tool roll/pitch/yaw/reach/height
    GET  /api/topics   ROS topics with type and publisher/subscriber counts
    POST /api/pose     {"roll":0, "pitch":-90, "yaw":30, "reach":0.25, "height":0.15}
    POST /api/joints   {"positions":[j1, j2, j3, j4, j5]}
    POST /api/stop     hold the current position

Example:
    curl -X POST localhost:8080/api/pose -d '{"roll":45,"pitch":-90,"yaw":0,"reach":0.25,"height":0.12}'
"""

import json
import math
import os
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from arm_control.kinematics import (
    DEFAULT_GEOMETRY,
    JOINT_NAMES,
    clamp_to_limits,
    solve_orientation,
    tool_orientation,
)
from arm_control.ros_utils import TRAJECTORY_TOPIC, single_point_trajectory, travel_time

CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".svg": "image/svg+xml",
    ".json": "application/json",
}


class WebControlNode(Node):
    def __init__(self):
        super().__init__("web_control")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8080)
        self.declare_parameter("max_speed", 1.5)  # rad/s, fastest any joint may move

        self._lock = threading.Lock()
        self._q = None  # latest joint positions (radians, JOINT_NAMES order)
        self._q_time = 0.0  # time.monotonic() of the latest /joint_states
        self._last = {"ok": True, "message": "no command yet", "target": None}

        self._pub = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)

    # ---- ROS side ---------------------------------------------------------
    def _on_joint_states(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            with self._lock:
                self._q = [pos[n] for n in JOINT_NAMES]
                self._q_time = time.monotonic()

    def _move(self, q, speed=1.0):
        q = clamp_to_limits(q)
        with self._lock:
            current = self._q
        max_speed = self.get_parameter("max_speed").value * max(0.1, min(speed, 2.0))
        self._pub.publish(single_point_trajectory(q, travel_time(current, q, max_speed)))
        return q

    # ---- HTTP API ---------------------------------------------------------
    def api_state(self):
        with self._lock:
            q, age, last = self._q, time.monotonic() - self._q_time, dict(self._last)
        out = {
            "connected": q is not None and age < 1.0,
            "joint_names": JOINT_NAMES,
            "limits": [[math.degrees(lo), math.degrees(hi)] for lo, hi in DEFAULT_GEOMETRY.limits],
            "geometry": {
                "base_height": DEFAULT_GEOMETRY.base_height,
                "turret_height": DEFAULT_GEOMETRY.turret_height,
                "L1": DEFAULT_GEOMETRY.L1,
                "L2": DEFAULT_GEOMETRY.L2,
                "wrist_len": DEFAULT_GEOMETRY.wrist_len,
                "gripper_len": DEFAULT_GEOMETRY.gripper_len,
            },
            "last_command": last,
            "joints": None,
            "pose": None,
        }
        if q is not None:
            roll, pitch, yaw, reach, height = tool_orientation(q)
            out["joints"] = [math.degrees(v) for v in q]
            out["pose"] = {
                "roll": math.degrees(roll),
                "pitch": math.degrees(pitch),
                "yaw": math.degrees(yaw),
                "reach": reach,
                "height": height,
            }
        return 200, out

    def api_topics(self):
        topics = []
        for name, types in sorted(self.get_topic_names_and_types()):
            topics.append({
                "name": name,
                "type": ", ".join(types),
                "publishers": self.count_publishers(name),
                "subscribers": self.count_subscribers(name),
            })
        return 200, {"topics": topics}

    def api_pose(self, body):
        try:
            args = [math.radians(float(body[k])) for k in ("yaw", "pitch", "roll")]
            args += [float(body["reach"]), float(body["height"])]
        except (KeyError, TypeError, ValueError):
            return 400, {"ok": False, "message": "need numbers: roll, pitch, yaw (deg), reach, height (m)"}
        res = solve_orientation(*args)
        result = {
            "ok": res.success,
            "message": res.message,
            "target": [math.degrees(v) for v in res.joints] if res.joints else None,
        }
        if res.success:
            self._move(res.joints, float(body.get("speed", 1.0)))
        with self._lock:
            self._last = result
        return 200, result

    def api_joints(self, body):
        try:
            q = [math.radians(float(v)) for v in body["positions"]]
            assert len(q) == len(JOINT_NAMES)
        except (KeyError, TypeError, ValueError, AssertionError):
            return 400, {"ok": False, "message": f"need positions: list of {len(JOINT_NAMES)} angles (deg)"}
        q = self._move(q, float(body.get("speed", 1.0)))
        result = {"ok": True, "message": "ok", "target": [math.degrees(v) for v in q]}
        with self._lock:
            self._last = result
        return 200, result

    def api_stop(self, _body):
        with self._lock:
            q = self._q
        if q is None:
            return 409, {"ok": False, "message": "no /joint_states yet"}
        self._pub.publish(single_point_trajectory(q, 0.2))
        return 200, {"ok": True, "message": "holding position", "target": [math.degrees(v) for v in q]}


def make_handler(node: WebControlNode, web_root: str):
    routes_get = {"/api/state": node.api_state, "/api/topics": node.api_topics}
    routes_post = {"/api/pose": node.api_pose, "/api/joints": node.api_joints, "/api/stop": node.api_stop}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):  # keep the terminal quiet (UI polls ~10x/s)
            pass

        def _send(self, code, body: bytes, ctype: str):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code, obj):
            self._send(code, json.dumps(obj).encode(), "application/json")

        def do_GET(self):
            path = urlparse(self.path).path
            if path in routes_get:
                return self._json(*routes_get[path]())
            # static files, confined to web_root
            rel = "index.html" if path in ("", "/") else path.lstrip("/")
            # normpath (not realpath): --symlink-install makes these files symlinks into src/
            full = os.path.normpath(os.path.join(web_root, rel))
            if not full.startswith(os.path.normpath(web_root) + os.sep) or not os.path.isfile(full):
                return self._json(404, {"message": "not found"})
            with open(full, "rb") as f:
                ctype = CONTENT_TYPES.get(os.path.splitext(full)[1], "application/octet-stream")
                self._send(200, f.read(), ctype)

        def do_POST(self):
            path = urlparse(self.path).path
            if path not in routes_post:
                return self._json(404, {"message": "not found"})
            try:
                length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(length) or b"{}")
            except (ValueError, json.JSONDecodeError):
                return self._json(400, {"ok": False, "message": "body must be JSON"})
            self._json(*routes_post[path](body))

    return Handler


def main():
    rclpy.init()
    node = WebControlNode()
    web_root = os.path.join(get_package_share_directory("arm_control"), "web")
    host = node.get_parameter("host").value
    port = node.get_parameter("port").value
    server = ThreadingHTTPServer((host, port), make_handler(node, web_root))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"Web control on http://localhost:{port}  (serving {web_root})")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
