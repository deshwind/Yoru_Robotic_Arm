"""
web_control - Arm Studio: control the arm from a web browser.

    ros2 run arm_control web_control                    # then open http://localhost:8080
    ros2 run arm_control web_control --ros-args -p port:=9000

It is a normal ROS node with a tiny HTTP server inside (Python standard library
only, nothing to install). The browser never talks ROS directly:

    browser  --HTTP JSON-->  web_control  --JointTrajectory-->  arm / gripper controllers
    browser  <--HTTP JSON--  web_control  <--JointState-------  /joint_states
                                          <--Gazebo services--  block positions

HTTP API (angles in DEGREES, distances in METRES, so it is easy to curl):
    GET  /api/state         joints, gripper, tool pose, blocks, demo status
    GET  /api/robot         the robot's links/joints/meshes (parsed from /robot_description)
    GET  /api/topics        ROS topics with type and publisher/subscriber counts
    POST /api/pose          {"x":0.35, "y":0, "z":0.15, "roll":0, "pitch":0, "yaw":30}
    POST /api/joints        {"positions":[j1, j2, j3, j4, j5, j6]}
    POST /api/gripper       {"action":"open"} | {"action":"close"} | {"width_mm":30}
    POST /api/home          go to the home pose
    POST /api/stop          hold the current position (and stop the demo)
    POST /api/reset_blocks  put the blocks back where they started
    POST /api/demo          {"action":"start"} | {"action":"stop"}  (runs pick_place)

roll = pitch = yaw = 0 means the gripper points straight down (see kinematics.py).

Example:
    curl -X POST localhost:8080/api/pose -d '{"x":0.32,"y":-0.14,"z":0.12,"roll":0,"pitch":0,"yaw":0}'
"""

import collections
import json
import math
import os
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from arm_control.arm_client import TABLE_HEIGHT
from arm_control.kinematics import (
    GRIPPER_JOINTS,
    GRIPPER_OPEN,
    JOINT_NAMES,
    LIMITS,
    clamp_to_limits,
    home_joints,
    solve_pose,
    tool_pose,
)
from arm_control.ros_utils import (
    GRIPPER_TOPIC,
    TRAJECTORY_TOPIC,
    gripper_trajectory,
    single_point_trajectory,
    travel_time,
)

CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".svg": "image/svg+xml",
    ".json": "application/json",
}
BLOCK_COLORS = {"red": [0.85, 0.15, 0.12], "green": [0.2, 0.7, 0.25], "blue": [0.15, 0.35, 0.85]}


def parse_robot(urdf_xml: str) -> dict:
    """URDF -> {links: {name: [visual...]}, joints: [...]} for the browser's 3D view."""
    root = ET.fromstring(urdf_xml)

    def origin(el):
        o = el.find("origin") if el is not None else None
        xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        return xyz, rpy

    links = {}
    for link in root.findall("link"):
        visuals = []
        for vis in link.findall("visual"):
            xyz, rpy = origin(vis)
            geom = vis.find("geometry")
            mesh, box, cyl = geom.find("mesh"), geom.find("box"), geom.find("cylinder")
            v = {"xyz": xyz, "rpy": rpy}
            if mesh is not None:
                fname = os.path.splitext(os.path.basename(mesh.get("filename")))[0]
                v["mesh"] = f"/meshes/{fname}.json"
            elif box is not None:
                v["box"] = [float(s) for s in box.get("size").split()]
            elif cyl is not None:
                v["cylinder"] = [float(cyl.get("radius")), float(cyl.get("length"))]
            else:
                continue
            visuals.append(v)
        links[link.get("name")] = visuals
    joints = []
    for j in root.findall("joint"):
        xyz, rpy = origin(j)
        axis = j.find("axis")
        joints.append({
            "name": j.get("name"), "type": j.get("type"),
            "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
            "xyz": xyz, "rpy": rpy,
            "axis": [float(v) for v in (axis.get("xyz") if axis is not None else "1 0 0").split()],
        })
    return {"links": links, "joints": joints}


class WebControlNode(Node):
    def __init__(self):
        super().__init__("web_control")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8080)
        self.declare_parameter("max_speed", 1.2)  # rad/s, fastest any joint may move
        self.declare_parameter("blocks", ["red_block", "green_block", "blue_block"])

        self._lock = threading.Lock()
        self._q = None  # latest arm joint positions (radians)
        self._finger = None  # latest left finger position (m)
        self._q_time = 0.0
        self._grip_cmd = GRIPPER_OPEN
        self._last = {"ok": True, "message": "no command yet", "target": None}
        self._robot = None  # parsed /robot_description
        self._blocks = {}  # name -> pose dict (base_link frame)
        self._block_start = {}  # first pose seen, for "reset blocks"
        self._demo = None  # subprocess running pick_place
        self._demo_log = collections.deque(maxlen=12)

        cb = ReentrantCallbackGroup()
        self._pub = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
        self._grip_pub = self.create_publisher(JointTrajectory, GRIPPER_TOPIC, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self._on_description, latched)

        # Gazebo block poses (only when Gazebo + the gazebo_ros_state plugin are running)
        self._get_state = self._set_state = None
        try:
            from gazebo_msgs.srv import GetEntityState, SetEntityState

            self._get_state = self.create_client(GetEntityState, "/gazebo/get_entity_state", callback_group=cb)
            self._set_state = self.create_client(SetEntityState, "/gazebo/set_entity_state", callback_group=cb)
            self._GetReq, self._SetReq = GetEntityState.Request, SetEntityState.Request
            self.create_timer(0.2, self._poll_blocks, callback_group=cb)
        except ImportError:
            pass

    # ---- ROS side ---------------------------------------------------------
    def _on_joint_states(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        with self._lock:
            if all(n in pos for n in JOINT_NAMES):
                self._q = [pos[n] for n in JOINT_NAMES]
                self._q_time = time.monotonic()
            if GRIPPER_JOINTS[0] in pos:
                self._finger = pos[GRIPPER_JOINTS[0]]

    def _on_description(self, msg: String):
        try:
            robot = parse_robot(msg.data)
        except ET.ParseError as e:
            self.get_logger().error(f"could not parse /robot_description: {e}")
            return
        with self._lock:
            self._robot = robot

    def _poll_blocks(self):
        if not self._get_state.service_is_ready():
            return
        for name in self.get_parameter("blocks").value:
            fut = self._get_state.call_async(self._GetReq(name=name, reference_frame="world"))
            fut.add_done_callback(lambda f, n=name: self._on_block(n, f))

    def _on_block(self, name, fut):
        res = fut.result()
        if res is None or not res.success:
            return
        p, o = res.state.pose.position, res.state.pose.orientation
        pose = {"x": p.x, "y": p.y, "z": p.z - TABLE_HEIGHT, "q": [o.x, o.y, o.z, o.w]}
        with self._lock:
            self._blocks[name] = pose
            self._block_start.setdefault(name, pose)

    def _move(self, q, speed=1.0):
        q = clamp_to_limits(q)
        with self._lock:
            current = self._q
        max_speed = self.get_parameter("max_speed").value * max(0.1, min(speed, 2.0))
        self._pub.publish(single_point_trajectory(q, travel_time(current, q, max_speed)))
        return q

    def _remember(self, result):
        with self._lock:
            self._last = result
        return 200, result

    def _demo_running(self):
        return self._demo is not None and self._demo.poll() is None

    # ---- HTTP API ---------------------------------------------------------
    def api_state(self):
        with self._lock:
            q, finger, age = self._q, self._finger, time.monotonic() - self._q_time
            last, grip_cmd = dict(self._last), self._grip_cmd
            blocks = dict(self._blocks)
        out = {
            "connected": q is not None and age < 1.0,
            "joint_names": JOINT_NAMES,
            "limits": [[math.degrees(lo), math.degrees(hi)] for lo, hi in LIMITS],
            "last_command": last,
            "joints": None,
            "fingers": None,
            "pose": None,
            "gripper": None,
            "blocks": [
                {"name": n, "color": next((c for k, c in BLOCK_COLORS.items() if n.startswith(k)), [0.7, 0.7, 0.7]), **b}
                for n, b in sorted(blocks.items())
            ],
            "demo": {"running": self._demo_running(), "log": list(self._demo_log)},
        }
        if q is not None:
            x, y, z, roll, pitch, yaw = tool_pose(q)
            out["joints"] = [math.degrees(v) for v in q]
            out["pose"] = {"x": x, "y": y, "z": z,
                           "roll": math.degrees(roll), "pitch": math.degrees(pitch), "yaw": math.degrees(yaw)}
        if finger is not None:
            out["fingers"] = finger
            out["gripper"] = {
                "width_mm": 2000 * finger,
                "target_mm": 2000 * grip_cmd,
                "holding": grip_cmd < 0.005 and finger > 0.005,
            }
        return 200, out

    def api_robot(self):
        with self._lock:
            robot = self._robot
        if robot is None:
            return 503, {"message": "no /robot_description yet"}
        return 200, robot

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
            x, y, z = (float(body[k]) for k in ("x", "y", "z"))
            roll, pitch, yaw = (math.radians(float(body.get(k, 0.0))) for k in ("roll", "pitch", "yaw"))
        except (KeyError, TypeError, ValueError):
            return 400, {"ok": False, "message": "need numbers: x, y, z (m) and roll, pitch, yaw (deg)"}
        if z < 0.0:
            return self._remember({"ok": False, "message": "that is below the table top (z < 0)", "target": None})
        with self._lock:
            seed = self._q
        res = solve_pose(x, y, z, roll, pitch, yaw, seed=seed)
        result = {
            "ok": res.success,
            "message": res.message,
            "target": [math.degrees(v) for v in res.joints] if res.joints else None,
        }
        if res.success:
            self._move(res.joints, float(body.get("speed", 1.0)))
        return self._remember(result)

    def api_joints(self, body):
        try:
            q = [math.radians(float(v)) for v in body["positions"]]
            assert len(q) == len(JOINT_NAMES)
        except (KeyError, TypeError, ValueError, AssertionError):
            return 400, {"ok": False, "message": f"need positions: list of {len(JOINT_NAMES)} angles (deg)"}
        q = self._move(q, float(body.get("speed", 1.0)))
        return self._remember({"ok": True, "message": "ok", "target": [math.degrees(v) for v in q]})

    def api_home(self, body):
        q = self._move(home_joints(), float(body.get("speed", 1.0)))
        return self._remember({"ok": True, "message": "going home", "target": [math.degrees(v) for v in q]})

    def api_gripper(self, body):
        action = str(body.get("action", "")).lower()
        if action == "open":
            width = GRIPPER_OPEN
        elif action == "close":
            width = 0.0
        else:
            try:
                width = float(body["width_mm"]) / 2000
            except (KeyError, TypeError, ValueError):
                return 400, {"ok": False, "message": 'need {"action":"open"|"close"} or {"width_mm": number}'}
        width = min(max(width, 0.0), GRIPPER_OPEN)
        with self._lock:
            self._grip_cmd = width
        self._grip_pub.publish(gripper_trajectory(width, 0.6))
        return 200, {"ok": True, "message": f"gripper -> {2000 * width:.0f} mm"}

    def api_stop(self, _body):
        self._stop_demo()
        with self._lock:
            q = self._q
        if q is None:
            return 409, {"ok": False, "message": "no /joint_states yet"}
        self._pub.publish(single_point_trajectory(q, 0.2))
        return self._remember({"ok": True, "message": "holding position", "target": [math.degrees(v) for v in q]})

    def api_reset_blocks(self, _body):
        if self._set_state is None or not self._set_state.service_is_ready():
            return 503, {"ok": False, "message": "Gazebo isn't running"}
        with self._lock:
            starts = dict(self._block_start)
        for name, b in starts.items():
            req = self._SetReq()
            req.state.name = name
            req.state.reference_frame = "world"
            pos, ori = req.state.pose.position, req.state.pose.orientation
            pos.x, pos.y, pos.z = b["x"], b["y"], b["z"] + TABLE_HEIGHT + 0.002
            ori.x, ori.y, ori.z, ori.w = b["q"]
            self._set_state.call_async(req)
        return 200, {"ok": True, "message": f"reset {len(starts)} blocks"}

    def api_demo(self, body):
        if str(body.get("action", "start")) == "stop":
            self._stop_demo()
            return 200, {"ok": True, "message": "demo stopped"}
        if self._demo_running():
            return 409, {"ok": False, "message": "demo already running"}
        self._demo_log.clear()
        self._demo = subprocess.Popen(
            ["ros2", "run", "arm_control", "pick_place"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, start_new_session=True,
        )
        threading.Thread(target=self._read_demo, args=(self._demo,), daemon=True).start()
        return 200, {"ok": True, "message": "pick & place demo started"}

    def _read_demo(self, proc):
        for line in proc.stdout:
            line = line.strip()
            if "]: " in line:
                line = line.split("]: ", 1)[1]
            if line:
                self._demo_log.append(line)

    def _stop_demo(self):
        if self._demo_running():
            os.killpg(self._demo.pid, signal.SIGINT)


def make_handler(node: WebControlNode, web_root: str, mesh_root: str):
    routes_get = {"/api/state": node.api_state, "/api/topics": node.api_topics, "/api/robot": node.api_robot}
    routes_post = {
        "/api/pose": node.api_pose, "/api/joints": node.api_joints, "/api/stop": node.api_stop,
        "/api/gripper": node.api_gripper, "/api/home": node.api_home,
        "/api/reset_blocks": node.api_reset_blocks, "/api/demo": node.api_demo,
    }

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):  # keep the terminal quiet (UI polls ~10x/s)
            pass

        def _send(self, code, body: bytes, ctype: str, cache=False):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "max-age=300" if cache else "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code, obj):
            self._send(code, json.dumps(obj).encode(), "application/json")

        def _file(self, root, rel, cache=False):
            # normpath (not realpath): --symlink-install makes these files symlinks into src/
            full = os.path.normpath(os.path.join(root, rel))
            if not full.startswith(os.path.normpath(root) + os.sep) or not os.path.isfile(full):
                return self._json(404, {"message": "not found"})
            with open(full, "rb") as f:
                ctype = CONTENT_TYPES.get(os.path.splitext(full)[1], "application/octet-stream")
                self._send(200, f.read(), ctype, cache)

        def do_GET(self):
            path = urlparse(self.path).path
            if path in routes_get:
                return self._json(*routes_get[path]())
            if path.startswith("/meshes/"):
                return self._file(mesh_root, path[len("/meshes/"):], cache=True)
            return self._file(web_root, "index.html" if path in ("", "/") else path.lstrip("/"))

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
    mesh_root = os.path.join(get_package_share_directory("arm_description"), "meshes", "web")
    host = node.get_parameter("host").value
    port = node.get_parameter("port").value
    server = ThreadingHTTPServer((host, port), make_handler(node, web_root, mesh_root))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"Arm Studio on http://localhost:{port}")
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node._stop_demo()
        server.shutdown()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
