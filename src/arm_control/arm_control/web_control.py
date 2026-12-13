"""
web_control - Yoru Arm: control the arm from a web browser.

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
    POST /api/gripper       {"action":"open"} | {"action":"grip","force_n":3} | {"width_mm":30}
    POST /api/home          go to the home pose
    POST /api/stop          EMERGENCY STOP (latching): stop the AI, demo and arm, switch off the
                            arm controller so nothing can move it, keep the gripper's grip
    POST /api/estop/release let the arm move again
    POST /api/reset_blocks  put the blocks back where they started
    POST /api/demo          {"action":"start"} | {"action":"stop"}  (runs pick_place)
    GET  /api/scene         the objects on the table (shapes, colours) for the 3D view
    GET  /api/camera.jpg    live wrist camera picture; /api/camera/annotated.jpg = last look_at_table
    GET  /api/camera/stream live camera as an MJPEG stream (each new frame is pushed as soon as it arrives)

  AI chat (see agent.py; needs an Anthropic API key):
    POST /api/chat          {"text": "put the egg in the tray"}   starts one chat turn
    GET  /api/chat?after=N  chat events after number N, plus busy / key status
    POST /api/chat/stop     stop the AI and the arm
    POST /api/chat/reset    start a new conversation
    POST /api/chat/key      {"key": "sk-ant-...", "remember": true}  use this API key (remember = save
                            it in ~/.config/yoru_arm, readable only by you, never in the repo)
    POST /api/chat/key/forget   delete the saved key

  One-click actions and history (used by click-to-pick and notifications):
    POST /api/inspect       {"u": 320, "v": 240, "view": "live"|"look"}  what object is at that camera pixel
    POST /api/skill         {"action": "pick_at", "x":.., "y":.., "force_n": 3} | {"action": "tray"} |
                            {"action": "put_back"} | {"action": "look"} | {"action": "home"}
    GET  /api/activity?after=N   what the arm did (picked, placed, broke, ...), for notifications
    GET  /api/objects/<id>.jpg   picture of one object from the last look (object cards)

  Tasks (routines, voice commands, "tidy up"): a list of steps run one after another
    POST /api/task          {"name": "Egg to tray", "steps": [{"do": "pick", "target": "egg", "grip": "touch"},
                                                              {"do": "tray"}]}
         steps: look | pick {target: "egg" / "red block" / "any", grip: "touch" or newtons} | tray |
                put_back | place {x, y} | open | grip {force_n} | move {x, y, z, roll, pitch, yaw} |
                home | wait {seconds} | tidy | sort (by colour into the zones at the front) |
                stack {target, on} | tower (stack the blocks) | handover {target?} | undo
    POST /api/handover/pull pull on the held object (simulator: plays the person taking it)
    POST /api/memory/forget forget the grips learned for each object
    POST /api/project       {"u":.., "v":.., "view": "live"|"look"}  table point under a camera pixel
    POST /api/record        {"action": "start"} | {"action": "stop"} -> the steps you did (teach by showing)
    POST /api/settings      {"careful": true}  slow & careful moves
    POST /api/task/stop     stop the running task (the arm holds still; not an emergency stop)

roll = pitch = yaw = 0 means the gripper points straight down (see kinematics.py).

Example:
    curl -X POST localhost:8080/api/pose -d '{"x":0.32,"y":-0.14,"z":0.12,"roll":0,"pitch":0,"yaw":0}'
"""

import base64
import collections
import io
import json
import math
import os
import random
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory

from arm_control.arm_client import TABLE_HEIGHT
from arm_control.arm_client import Cancelled
from arm_control.skills import RobotSkills
from arm_control import scene_objects
from arm_control.stats import Stats
from arm_control import drawing
from arm_control.planning import obstacles_from_scene
from arm_control.perception import image_to_base64
import numpy as np

try:  # the chat needs the `anthropic` package (pip install anthropic)
    from arm_control.agent import MODEL, ArmAgent
except ImportError as _e:  # keep the rest of Yoru Arm working without it
    ArmAgent, MODEL, _AGENT_IMPORT_ERROR = None, None, str(_e)
from arm_control.kinematics import (
    GRIPPER_JOINTS,
    GRIPPER_OPEN,
    JOINT_NAMES,
    LIMITS,
    clamp_to_limits,
    forward_kinematics,
    home_joints,
    solve_pose,
    tool_pose,
)
from arm_control.ros_utils import (
    GRIPPER_COMMAND_TOPIC,
    GRIPPER_STATE_TOPIC,
    TRAJECTORY_TOPIC,
    gripper_grip_cmd,
    gripper_open_cmd,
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


def load_scene() -> list:
    """Objects on the table, written by arm_bringup/scripts/make_world.py."""
    try:
        path = os.path.join(get_package_share_directory("arm_bringup"), "worlds", "scene.json")
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError, LookupError):
        return []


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


def _jpeg(rgb, quality=80) -> bytes:
    from PIL import Image

    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


class WebControlNode(Node):
    def __init__(self):
        super().__init__("web_control")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8080)
        self.declare_parameter("https_port", 8443)  # 0 = no https server
        self.declare_parameter("max_speed", 1.2)  # rad/s, fastest any joint may move
        self.scene = load_scene()
        # the starting objects: reset brings exactly these back (scene editor)
        self._default_scene = [dict(o) for o in self.scene]
        self._parked = {}  # name -> kind of objects taken off the table (parked on the floor)
        self.ink, self._ink_version, self._ink_pen_down = [], 0, False  # what the marker drew
        self.stats = Stats()  # what the arm has done, for the Stats page
        self._scene_version = 0

        self._lock = threading.Lock()
        self._q = None  # latest arm joint positions (radians)
        self._finger = None  # latest left finger position (m)
        self._q_time = 0.0
        self._last = {"ok": True, "message": "no command yet", "target": None}
        self._robot = None  # parsed /robot_description
        self._blocks = {}  # name -> pose dict (base_link frame)
        self._block_start = {}  # first pose seen, for "reset blocks"
        self._demo = None  # subprocess running pick_place
        self._demo_log = collections.deque(maxlen=12)
        self._chat_events = []  # (number, event) for the chat panel
        self._chat_lock = threading.Lock()
        self._chat_n = 0
        self._activity = []  # (number, event) for notifications + history
        self._activity_n = 0
        self.estop = False
        self._task = {"running": False, "name": None, "step": 0, "total": 0, "now": "", "log": []}
        self._task_cancel = False
        self._recording = None  # list of steps while "teach by showing" is recording
        self._rec_pose = None  # last pose command not yet recorded (recorded once the arm settles)
        self._rec_pose_t = 0.0
        self._zone_used = {}  # sorting slot -> object
        self.create_timer(0.2, self._record_tick)

        cb = ReentrantCallbackGroup()
        self._pub = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
        self._grip_pub = self.create_publisher(String, GRIPPER_COMMAND_TOPIC, 10)
        self._grip_state = {}
        self.create_subscription(String, GRIPPER_STATE_TOPIC, self._on_grip_state, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self._on_description, latched)
        self._estop_pub = self.create_publisher(Bool, "/estop", latched)
        self._brake_pub = self.create_publisher(Float64MultiArray, "/arm_brake/commands", 10)
        # realism.py settings for grip_controller (finger sensor noise); latched so it gets them on start
        self._realism_pub = self.create_publisher(
            String, "/yoru/realism", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._brake_q = None  # joint angles the brake holds
        self._estop_pub.publish(Bool(data=False))
        from controller_manager_msgs.srv import SwitchController

        self._SwitchReq = SwitchController.Request
        self.create_timer(0.05, self._hold_brake)
        self._switch = self.create_client(SwitchController, "/controller_manager/switch_controller",
                                          callback_group=ReentrantCallbackGroup())

        # Gazebo block poses (only when Gazebo + the gazebo_ros_state plugin are running)
        self._get_state = self._set_state = None
        try:
            from gazebo_msgs.srv import GetEntityState, SetEntityState

            self._get_state = self.create_client(GetEntityState, "/gazebo/get_entity_state", callback_group=cb)
            self._set_state = self.create_client(SetEntityState, "/gazebo/set_entity_state", callback_group=cb)
            self._GetReq, self._SetReq = GetEntityState.Request, SetEntityState.Request
            from gazebo_msgs.srv import DeleteEntity, SpawnEntity

            self._spawn = self.create_client(SpawnEntity, "/spawn_entity", callback_group=cb)
            self._delete = self.create_client(DeleteEntity, "/delete_entity", callback_group=cb)
            self._SpawnReq, self._DeleteReq = SpawnEntity.Request, DeleteEntity.Request
            self.create_timer(0.2, self._poll_blocks, callback_group=cb)
            self.create_timer(0.05, self._track_ink, callback_group=cb)
        except ImportError:
            pass

        # High-level skills (look / pick / place) and the AI chat that uses them
        self.skills = RobotSkills(self)
        self.skills.notify = self._on_skill_event
        self.skills.name_of = self.object_label
        if self._get_state is not None:
            self.skills.obstacles_fn = self._sim_obstacles
        self.agent = ArmAgent(self.skills, self._chat_emit) if ArmAgent else None

    # ---- ROS side ---------------------------------------------------------
    def _on_joint_states(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        with self._lock:
            if all(n in pos for n in JOINT_NAMES):
                bias = self.skills.arm.joint_bias if hasattr(self, "skills") else [0.0] * 6
                self._q = [pos[n] - b for n, b in zip(JOINT_NAMES, bias)]  # what the robot believes (realism.py)
                self._q_time = time.monotonic()
            if GRIPPER_JOINTS[0] in pos:
                self._finger = pos[GRIPPER_JOINTS[0]]

    def _on_grip_state(self, msg: String):
        try:
            state = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            self._grip_state = state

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
        for name in [o["name"] for o in self.scene]:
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
        sent = [v + b for v, b in zip(q, self.skills.arm.joint_bias)]  # calibration errors (realism.py)
        self._pub.publish(single_point_trajectory(sent, travel_time(current, q, max_speed)))
        return q

    # ---- drawing ------------------------------------------------------------
    def _pad(self):
        """(x, y, yaw, top z) of the drawing pad on the table, or None."""
        with self._lock:
            o = next((o for o in self.scene if o.get("kind") == "drawing_pad"), None)
            b = self._blocks.get(o["name"]) if o else None
        if not b:
            return None
        qx, qy, qz, qw = b["q"]
        return b["x"], b["y"], math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)), b["z"] + o["height"] / 2

    def _track_ink(self):
        """20 Hz: where the held marker's tip touches the pad, it leaves a line (the simulator can't draw)."""
        held = self.skills.held or {}
        label = held.get("label") or ""
        with self._lock:
            q = self._q
        pad = self._pad() if q is not None and ("marker" in label or "pen" in label) else None
        if pad is None:
            self._ink_pen_down = False
            return
        T = forward_kinematics(q)
        tip = T[:3, 3] + T[:3, 2] * held["grasp_z"]
        px, py, yaw, top = pad
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c * (tip[0] - px) + s * (tip[1] - py), -s * (tip[0] - px) + c * (tip[1] - py)
        down = abs(lx) < 0.075 and abs(ly) < 0.10 and tip[2] - top < 0.004
        if not down:
            self._ink_pen_down = False
            return
        p = [round(float(tip[0]), 4), round(float(tip[1]), 4)]
        with self._lock:
            if not self._ink_pen_down or not self.ink:
                self.ink.append([p])
            elif math.dist(self.ink[-1][-1], p) > 0.001:
                self.ink[-1].append(p)
            else:
                return
            self._ink_pen_down = True
            self._ink_version += 1

    def api_ink(self):
        pad = self._pad()
        with self._lock:
            return 200, {"strokes": [list(s) for s in self.ink], "z": pad[3] if pad else 0.003,
                         "version": self._ink_version}

    def api_ink_clear(self, _body=None):
        with self._lock:
            self.ink = []
            self._ink_version += 1
        return 200, {"ok": True, "message": "drawing cleared"}

    def api_scene_drawing(self, _body):
        """Lay out the drawing pad and the marker pen, moving anything in their way."""
        bad = self._scene_check()
        if bad:
            return bad
        pad_xy, pen_xy = (0.34, -0.03), (0.25, 0.13)
        for kind, (x, y) in (("drawing_pad", pad_xy), ("marker", pen_xy)):
            o = next((o for o in self.scene if o.get("kind") == kind), None)
            if o is None:
                name, label = scene_objects.unique_name(kind, [o["name"] for o in self.scene] + list(self._parked))
                self._spawn_entity(kind, name, x, y, 0.0, label)
            else:
                self._set_pose(o["name"], x, y, o["height"] / 2, [0.0, 0.0, 0.0, 1.0])
                with self._lock:
                    self._blocks[o["name"]] = {"x": x, "y": y, "z": o["height"] / 2, "q": [0.0, 0.0, 0.0, 1.0]}
        # anything on or next to the pad or the pen goes somewhere else
        keep_out = [(pad_xy[0], pad_xy[1], 0.13), (pen_xy[0], pen_xy[1], 0.03)]
        held = self.skills.arm.grip_state.get("grasped") or ""
        with self._lock:
            blocks, scene = dict(self._blocks), list(self.scene)
        placed = list(keep_out)
        moved = 0
        for o in scene:
            if o.get("kind") in ("drawing_pad", "marker") or o["name"] == held or o["name"] not in blocks:
                continue
            b, kind = blocks[o["name"]], o.get("kind", o["name"])
            r = scene_objects.footprint(scene_objects.KINDS[kind]) if kind in scene_objects.KINDS else 0.04
            if all(math.hypot(b["x"] - x, b["y"] - y) > rr + r + 0.02 for x, y, rr in keep_out):
                placed.append((b["x"], b["y"], r))
                continue
            spot = scene_objects.free_spot(kind, placed) if kind in scene_objects.KINDS else None
            if spot is None:
                self._remove_entity(o["name"])  # no room: off the table it goes
            else:
                self._set_pose(o["name"], *spot, o["height"] / 2, b["q"])
                placed.append((*spot, r))
            moved += 1
        self.skills.detections = {}
        self.skills.moves.clear()
        self.api_ink_clear()
        self._log("scene", "info", "Set up for drawing: the pad and the marker are on the table")
        return 200, {"ok": True, "message": f"ready to draw (moved {moved} thing(s) out of the way)"}

    def _pour_stream(self, q):
        """While pouring: where the open top of the held object is, and whether it's tipped enough to flow."""
        p = self.skills.pouring
        if not p or q is None:
            return None
        T = forward_kinematics(q)
        mouth = T[:3, 3] - T[:3, 2] * p["top"]  # the top is on the palm side of the fingers
        over_tray = abs(mouth[0] - 0.08) < 0.12 and abs(mouth[1] - 0.36) < 0.12
        return {"label": p.get("label"), "mouth": [round(float(v), 4) for v in mouth],
                "flowing": bool(T[2, 2] > -0.3), "floor": 0.006 if over_tray else 0.0}

    def _sim_obstacles(self):
        """Exact object positions from the simulator, for collision checking (not what's in the hand)."""
        with self._lock:
            blocks, scene = dict(self._blocks), list(self.scene)
        held = self.skills.arm.grip_state.get("grasped") or ""
        flat = {o["name"] for o in scene if o.get("flat")}
        objs = [{"name": n, **b} for n, b in blocks.items() if n != held and n not in flat]
        self.skills.entity_labels = {o["name"]: o["label"] for o in scene}
        return obstacles_from_scene(objs, {o["name"]: o for o in scene})

    def _collision(self, q, whole_path=False):
        """
        What moving to q would hit (None = fine). Teleop steps check the target
        with the hand allowed to touch things (you reach for them); big moves
        (home, joint sliders) need a clear path all the way.
        """
        planner = self.skills.arm.planner
        if planner is None:
            return None
        self.skills._update_world()
        with self._lock:
            now = self._q
        if whole_path and now is not None:
            return None if planner.plan(now, q, time_budget=0.5) else planner.last_hit
        return planner.body_in_collision(q)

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
            last, grip = dict(self._last), dict(self._grip_state)
            blocks = dict(self._blocks)
        broken = set(self.skills.broken)
        out = {
            "connected": q is not None and age < 1.0,
            "joint_names": JOINT_NAMES,
            "limits": [[math.degrees(lo), math.degrees(hi)] for lo, hi in LIMITS],
            "last_command": last,
            "joints": None,
            "fingers": None,
            "pose": None,
            "gripper": None,
            "objects": [{"name": n, "broken": n in broken, **b} for n, b in sorted(blocks.items())],
            "scene_version": self._scene_version,
            "demo": {"running": self._demo_running(), "log": list(self._demo_log)},
            "detections": [{**d.summary(), "label": self.object_label(d.x, d.y, top=d.height)}
                           for d in self.skills.detections.values()],
            "tray_free": self.skills.tray_free(),
            "zones": [{"color": c, "x": x, "y": y, "used": (x, y) in self._zone_used} for c, x, y in self.sort_slots()],
            "recording": None if self._recording is None else len(self._recording),
            "careful": self.skills.careful,
            "handover_waiting": self.skills.handover_waiting,
            "pouring": self._pour_stream(q),
            "realism": {"level": self.skills.realism.level.name, "coping": self.skills.coping,
                        "correction_mm": [round(v * 1000, 1) for v in self.skills.camera_correction],
                        "last_grasp_true": self.skills.last_grasp_true},
            "ink_version": self._ink_version,
            "memory": self.skills.memory,
            "undo": ({"label": self.skills.moves[-1].get("label"), "kind": self.skills.moves[-1]["kind"]}
                     if self.skills.moves else None),
            "task": dict(self._task, log=list(self._task["log"][-8:])),
            "holding": self.skills.held,
            "can_put_back": bool(self.skills.held and self.skills.last_pick_xy),
            "busy": bool(self.skills.lock.locked() or (self.agent and self.agent.busy) or self._task["running"]),
            "estop": self.estop,
        }
        if q is not None:
            x, y, z, roll, pitch, yaw = tool_pose(q)
            out["joints"] = [math.degrees(v) for v in q]
            out["pose"] = {"x": x, "y": y, "z": z,
                           "roll": math.degrees(roll), "pitch": math.degrees(pitch), "yaw": math.degrees(yaw)}
        if finger is not None:
            out["fingers"] = finger
            out["gripper"] = grip or {"width_mm": 2000 * finger, "holding": False}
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
        blocked = self._blocked()
        if blocked:
            return blocked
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
        hit = self._collision(res.joints) if res.success else None
        if hit:
            result = {"ok": False, "message": f"that would hit the {hit}", "target": result["target"], "collision": hit}
        elif res.success:
            self._move(res.joints, float(body.get("speed", 1.0)))
            if self._recording is not None:  # record where the arm ends up, once it settles
                self._rec_pose = {"do": "move", "x": round(x, 3), "y": round(y, 3), "z": round(z, 3),
                                  **{k: round(float(body.get(k, 0.0)), 1) for k in ("roll", "pitch", "yaw")}}
                self._rec_pose_t = time.monotonic()
        return self._remember(result)

    def api_joints(self, body):
        blocked = self._blocked()
        if blocked:
            return blocked
        try:
            q = [math.radians(float(v)) for v in body["positions"]]
            assert len(q) == len(JOINT_NAMES)
        except (KeyError, TypeError, ValueError, AssertionError):
            return 400, {"ok": False, "message": f"need positions: list of {len(JOINT_NAMES)} angles (deg)"}
        hit = self._collision(clamp_to_limits(q), whole_path=True)
        if hit:
            return self._remember({"ok": False, "message": f"that would hit the {hit}", "target": None, "collision": hit})
        q = self._move(q, float(body.get("speed", 1.0)))
        return self._remember({"ok": True, "message": "ok", "target": [math.degrees(v) for v in q]})

    def api_home(self, body):
        blocked = self._blocked()
        if blocked:
            return blocked
        q = home_joints()
        with self._lock:
            now = self._q
        planner = self.skills.arm.planner
        if planner is not None and now is not None:
            self.skills._update_world()
            path = planner.plan(now, q, time_budget=1.0)
            if path is None:
                return self._remember({"ok": False, "message": f"no safe way home: it would hit the {planner.last_hit}",
                                       "target": None})
            if len(path) > 2:  # a way round something
                self.skills.arm._send_path(path)
                return self._remember({"ok": True, "message": "going home (round an obstacle)",
                                       "target": [math.degrees(v) for v in q]})
        q = self._move(q, float(body.get("speed", 1.0)))
        return self._remember({"ok": True, "message": "going home", "target": [math.degrees(v) for v in q]})

    def api_gripper(self, body):
        """{"action":"open"} | {"action":"close"} | {"action":"grip","force_n":3} | {"width_mm":30}"""
        blocked = self._blocked()
        if blocked:
            return blocked
        action = str(body.get("action", "")).lower()
        try:
            if action in ("close", "grip"):
                force = min(max(float(body.get("force_n", 10.0)), 0.5), 20.0)
                self._grip_pub.publish(gripper_grip_cmd(force))
                self._record([{"do": "grip", "force_n": force}])
                return 200, {"ok": True, "message": f"gripping with {force:.1f} N"}
            width_mm = 2000 * GRIPPER_OPEN if action == "open" else float(body["width_mm"])
        except (KeyError, TypeError, ValueError):
            return 400, {"ok": False, "message": 'need {"action":"open"|"close"|"grip", "force_n": N} or {"width_mm": number}'}
        width_mm = min(max(width_mm, 0.0), 2000 * GRIPPER_OPEN)
        self._grip_pub.publish(gripper_open_cmd(width_mm))
        self._record([{"do": "open"}])
        return 200, {"ok": True, "message": f"gripper -> {width_mm:.0f} mm"}

    def api_stop(self, _body):
        """EMERGENCY STOP. Latches until api_estop_release."""
        first = not self.estop
        self.estop = True
        self._estop_pub.publish(Bool(data=True))  # grip_controller freezes the gripper
        self._stop_demo()
        self._task_cancel = True
        if self.agent:
            self.agent.stop()
        self.skills.cancel()  # stops a running skill and holds the current pose
        with self._lock:
            q = self._q
        if q is not None:
            self._pub.publish(single_point_trajectory(q, 0.1))
            if first:
                self._brake_q = list(q)
                self._hold_brake()
        switched = self._switch_arm_controller(False)  # now nothing else can move the arm either
        if first:
            self._log("stopped", "bad", "EMERGENCY STOP: arm locked in place")
        self.stats.record("estop")
        msg = "emergency stop: arm locked" + ("" if switched else " (controller manager not reachable)")
        return self._remember({"ok": True, "estop": True, "message": msg, "target": None})

    def api_reset_blocks(self, _body):
        if self._set_state is None or not self._set_state.service_is_ready():
            return 503, {"ok": False, "message": "Gazebo isn't running"}
        with self._lock:
            starts = dict(self._block_start)
        # let go of anything first: moving an object the gripper holds would yank the arm's grasp
        if self.skills.held or self.skills.arm.grip_state.get("grasped"):
            self._grip_pub.publish(gripper_open_cmd(2000 * GRIPPER_OPEN))
            end = time.monotonic() + 3.0  # until the simulator says it has really let go
            time.sleep(0.5)
            while self.skills.arm.grip_state.get("grasped") and time.monotonic() < end:
                time.sleep(0.1)
            self.skills.held = None
        # scene editor: take away what was added, bring back what was removed
        defaults = {o["name"]: o for o in self._default_scene}
        for o in list(self.scene):
            if o["name"] not in defaults:
                self._remove_entity(o["name"])
        present = {o["name"] for o in self.scene}
        for name, b in starts.items():
            if name not in defaults:
                continue
            if name not in present:
                self._parked.pop(name, None)  # it's parked: bring it back to where it started
                self._set_pose(name, b["x"], b["y"], b["z"], b["q"])
                continue
            self._set_pose(name, b["x"], b["y"], b["z"], b["q"])
        with self._lock:
            self.scene = [dict(o) for o in self._default_scene]
            self._scene_version += 1
        self.skills.mend_objects()
        self.skills.moves.clear()
        self.api_ink_clear()
        self.skills.held, self.skills.detections = None, {}
        self._zone_used = {}
        self._log("reset", "info", "Table reset: every object back in its place")
        return 200, {"ok": True, "message": f"reset {len(defaults)} objects"}

    # ---- scene editor -----------------------------------------------------
    def _wait(self, fut, timeout=5.0):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def _set_pose(self, name, x, y, z, q):
        req = self._SetReq()
        req.state.name = name
        req.state.reference_frame = "world"
        pos, ori = req.state.pose.position, req.state.pose.orientation
        pos.x, pos.y, pos.z = x, y, z + TABLE_HEIGHT + 0.002
        ori.x, ori.y, ori.z, ori.w = q
        self._set_state.call_async(req)

    # Objects taken off the table are never deleted: deleting a model while the
    # physics engine still has contacts with it can crash Gazebo Classic. They're
    # parked on the floor far from the table instead, and reused when an object
    # of the same kind is added again.
    def _park_spot(self, name):
        i = sorted(self._parked).index(name) if name in self._parked else len(self._parked)
        return -2.0 - 0.3 * (i % 8), -2.0 - 0.3 * (i // 8)

    def _spawn_entity(self, kind, name, x, y, yaw, label):
        h = scene_objects.height(scene_objects.KINDS[kind])
        q = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]
        reuse = next((n for n, k in sorted(self._parked.items()) if k == kind), None)
        if reuse is not None:  # bring a parked one back
            name = reuse
            label = next((o["label"] for o in self._default_scene if o["name"] == name), None) or label
            del self._parked[name]
            self._set_pose(name, x, y, h / 2, q)
        else:
            req = self._SpawnReq(name=name, xml=scene_objects.spawn_xml(kind, name, x, y, yaw), reference_frame="world")
            res = self._wait(self._spawn.call_async(req))
            if res is None or not res.success:
                raise RuntimeError(f"Gazebo couldn't add it: {getattr(res, 'status_message', 'no answer')}")
        with self._lock:
            self.scene = self.scene + [scene_objects.scene_entry(kind, name, label)]
            # known at once (the pose poll takes a moment), so the next free spot avoids it
            self._blocks[name] = {"x": x, "y": y, "z": h / 2, "q": q}
            self._scene_version += 1
        return name, label

    def _remove_entity(self, name):
        info = next((o for o in self.scene if o["name"] == name), {})
        self._parked[name] = info.get("kind", name)
        px, py = self._park_spot(name)
        req = self._SetReq()
        req.state.name = name
        req.state.reference_frame = "world"
        req.state.pose.position.x, req.state.pose.position.y = px, py
        req.state.pose.position.z = info.get("height", 0.05) / 2 + 0.002  # on the floor
        req.state.pose.orientation.w = 1.0
        res = self._wait(self._set_state.call_async(req))
        with self._lock:
            self.scene = [o for o in self.scene if o["name"] != name]
            self._blocks.pop(name, None)
            if not any(o["name"] == name for o in self._default_scene):
                self._block_start.pop(name, None)
            self._scene_version += 1
        if name in self.skills.broken:
            self.skills.broken.remove(name)
        return res is not None and res.success

    def _scene_check(self):
        """Common checks for changing the table: E-stop, busy, Gazebo there."""
        blocked = self._blocked()
        if blocked:
            return blocked
        if getattr(self, "_spawn", None) is None or not self._spawn.service_is_ready():
            return 503, {"ok": False, "message": "the simulator isn't running"}
        if self._task.get("running") or self._demo_running():
            return 409, {"ok": False, "message": "wait until the arm has finished"}
        return None

    def _taken_spots(self, skip=()):
        with self._lock:
            blocks, scene = dict(self._blocks), list(self.scene)
        out = []
        for o in scene:
            b = blocks.get(o["name"])
            if b and o["name"] not in skip:
                kind = o.get("kind", o["name"])
                r = scene_objects.footprint(scene_objects.KINDS[kind]) if kind in scene_objects.KINDS else 0.04
                out.append((b["x"], b["y"], r))
        return out

    def api_phone(self):
        """How to open the phone controller: addresses, a QR code, and the one-time Windows setup."""
        ip = lan_ip()
        port, sport = self.get_parameter("port").value, self.get_parameter("https_port").value
        url = f"https://{ip}:{sport}/phone.html" if ip and sport else (f"http://{ip}:{port}/phone.html" if ip else None)
        qr = None
        if url:
            try:
                import qrcode

                buf = io.BytesIO()
                qrcode.make(url, box_size=6, border=2).save(buf)
                qr = "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()
            except ImportError:
                pass  # optional (pip install qrcode): the address is shown anyway
        wsl = "microsoft" in open("/proc/version").read().lower() if os.path.exists("/proc/version") else False
        ports = [p for p in (port, sport) if p]
        setup = None
        if wsl:
            setup = "\n".join(["$ip = (wsl hostname -I).Split(\" \")[0]"] + [
                f"netsh interface portproxy add v4tov4 listenport={p} listenaddress=0.0.0.0 connectport={p} connectaddress=$ip"
                for p in ports] + [f'New-NetFirewallRule -DisplayName "Yoru Arm" -Direction Inbound -LocalPort {",".join(map(str, ports))} -Protocol TCP -Action Allow'])
        return 200, {"url": url, "http_url": f"http://{ip}:{port}/phone.html" if ip else None, "qr": qr, "setup": setup}

    # ---- your desk -> the robot's table (desk.py) ----------------------------
    SHEET_AT = (0.35, 0.0)  # where the sheet goes on the robot's table (its middle)

    def api_desk_scan(self, body):
        """A photo of a sheet of paper with things on it -> what's on it (mm) + a preview."""
        from arm_control import desk
        from PIL import Image, ImageDraw

        try:
            data = str(body.get("image", ""))
            raw = base64.b64decode(data.split(",", 1)[-1])
            rgb = np.array(Image.open(io.BytesIO(raw)).convert("RGB"))
        except (ValueError, OSError):
            return 400, {"ok": False, "message": "send the photo as image: a data URL (JPEG or PNG)"}
        found = desk.scan(rgb)
        out = {"ok": found.corners is not None and bool(found.objects), "message": found.message,
               "objects": [o.__dict__ for o in found.objects]}
        if found.flat is not None:  # the straightened sheet, with what was found outlined
            img = Image.fromarray(found.flat).convert("RGB")
            dr = ImageDraw.Draw(img)
            H = found.flat.shape[0]
            for k, o in enumerate(found.objects, 1):
                c, sn = math.cos(-o.yaw), math.sin(-o.yaw)
                cx, cy = o.x_mm + found.flat.shape[1] / 2, H / 2 - o.y_mm
                pts = [(cx + dx * c - dy * sn, cy + dx * sn + dy * c)
                       for dx, dy in ((-o.length_mm / 2, -o.width_mm / 2), (o.length_mm / 2, -o.width_mm / 2),
                                      (o.length_mm / 2, o.width_mm / 2), (-o.length_mm / 2, o.width_mm / 2))]
                dr.polygon(pts, outline=(124, 102, 232), width=2)
                dr.text((cx - 4, cy - 6), str(k), fill=(20, 20, 20))
            out["preview"] = "data:image/jpeg;base64," + image_to_base64(img)
        return 200, out

    def api_desk_copy(self, body):
        """Put twins of the scanned things on the robot's table, laid out like on the sheet (real size)."""
        bad = self._scene_check()
        if bad:
            return bad
        objs = body.get("objects") or []
        if not objs:
            return 400, {"ok": False, "message": "scan your desk first"}
        if len(objs) > 8:
            return 400, {"ok": False, "message": "8 things at most"}
        sx, sy = self.SHEET_AT
        # take away the twins of an earlier scan, and anything in the sheet's way
        for o in list(self.scene):
            if o.get("kind", "").startswith("desk_"):
                self._remove_entity(o["name"])
        with self._lock:
            blocks, scene = dict(self._blocks), list(self.scene)
        held = self.skills.arm.grip_state.get("grasped") or ""
        for o in scene:
            b = blocks.get(o["name"])
            if b and o["name"] != held and not o.get("flat") and abs(b["x"] - sx) < 0.16 and abs(b["y"] - sy) < 0.2:
                self._remove_entity(o["name"])
        sheet = next((o for o in self.scene if o.get("kind") == "paper_sheet"), None)
        if sheet is None:
            name, label = scene_objects.unique_name("paper_sheet", [o["name"] for o in self.scene] + list(self._parked))
            self._spawn_entity("paper_sheet", name, sx, sy, 0.0, label)
        # sheet frame -> table: its long side runs left-right as you see it from the front of the table
        made = []
        for n, o in enumerate(objs, 1):
            kind = scene_objects.add_desk_kind(n, o["shape"], o["length_mm"] / 1000, o["width_mm"] / 1000,
                                               o["rgb"], o["colour"])
            x, y = sx - o["y_mm"] / 1000, sy + o["x_mm"] / 1000
            name, label = scene_objects.unique_name(kind, [s_["name"] for s_ in self.scene] + list(self._parked))
            try:
                name, label = self._spawn_entity(kind, name, x, y, o["yaw"] + math.pi / 2, scene_objects.KINDS[kind]["label"])
            except RuntimeError as e:
                return 500, {"ok": False, "message": str(e)}
            made.append(label)
        self.skills.detections = {}
        self.skills.moves.clear()
        self._log("scene", "info", f"Copied your desk: {', '.join(made)}")
        return 200, {"ok": True, "message": f"put {len(made)} twin(s) on the robot's table (heights are a guess)", "made": made}

    def api_realism(self, body):
        """{"level": "perfect" | "realistic" | "rough", "coping": true} -> how messy the world is."""
        from arm_control.realism import LEVELS

        level = str(body.get("level", self.skills.realism.level.name))
        if level not in LEVELS:
            return 400, {"ok": False, "message": f"level must be one of {sorted(LEVELS)}"}
        self.skills.set_realism(level, bool(body.get("coping", self.skills.coping)))
        self._realism_pub.publish(String(data=json.dumps({"flex_noise_n": self.skills.realism.level.flex_noise_n})))
        self._log("settings", "info", f"Realism: {level}" + (", looking again up close before gripping" if self.skills.coping else ""))
        return 200, {"ok": True, **self.skills.realism.summary(), "coping": self.skills.coping}

    def api_stats(self):
        return 200, self.stats.summary({k: dict(v) for k, v in self.skills.memory.items()})

    def api_stats_clear(self, _body):
        self.stats.clear()
        return 200, {"ok": True, "message": "statistics cleared"}

    def api_scene_kinds(self):
        return 200, scene_objects.catalogue()

    def api_scene_add(self, body):
        bad = self._scene_check()
        if bad:
            return bad
        kind = str(body.get("kind", ""))
        if kind not in scene_objects.KINDS:
            return 400, {"ok": False, "message": f"kind must be one of {sorted(scene_objects.KINDS)}"}
        if len(self.scene) >= 14:
            return 409, {"ok": False, "message": "the table is full (14 objects); remove something first"}
        if "x" in body and "y" in body:
            x, y = float(body["x"]), float(body["y"])
        else:
            spot = scene_objects.free_spot(kind, self._taken_spots())
            if spot is None:
                return 409, {"ok": False, "message": "no free space on the table; remove or shuffle something first"}
            x, y = spot
        name, label = scene_objects.unique_name(kind, [o["name"] for o in self.scene] + list(self._parked))
        yaw = random.uniform(-0.6, 0.6) if scene_objects.KINDS[kind]["shape"] == "box" else 0.0
        try:
            name, label = self._spawn_entity(kind, name, x, y, yaw, label)
        except RuntimeError as e:
            return 500, {"ok": False, "message": str(e)}
        self.skills.detections = {}
        self._log("scene", "info", f"Added a {label} to the table")
        return 200, {"ok": True, "message": f"added the {label}", "name": name}

    def api_scene_remove(self, body):
        bad = self._scene_check()
        if bad:
            return bad
        name = str(body.get("name", ""))
        info = next((o for o in self.scene if o["name"] == name), None)
        if info is None:
            return 404, {"ok": False, "message": f"no object called {name!r}"}
        if self.skills.arm.grip_state.get("grasped") == name:
            return 409, {"ok": False, "message": f"I'm holding the {info['label']}; put it down first"}
        self._remove_entity(name)
        self.skills.detections = {}
        self.skills.moves = [m for m in self.skills.moves if m.get("label") != info["label"]]
        self._log("scene", "info", f"Took the {info['label']} off the table")
        return 200, {"ok": True, "message": f"removed the {info['label']}"}

    def api_scene_place(self, body):
        """{"name": "red_block", "x": 0.33, "y": -0.05, "yaw": 0}: put an object exactly there (for experiments)."""
        bad = self._scene_check()
        if bad:
            return bad
        o = next((o for o in self.scene if o["name"] == body.get("name")), None)
        if o is None:
            return 404, {"ok": False, "message": f"no object called {body.get('name')!r}"}
        x, y, yaw = float(body["x"]), float(body["y"]), float(body.get("yaw", 0.0))
        q = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]
        self._set_pose(o["name"], x, y, o["height"] / 2, q)
        with self._lock:
            self._blocks[o["name"]] = {"x": x, "y": y, "z": o["height"] / 2, "q": q}
        self.skills.detections = {}
        return 200, {"ok": True, "message": f"put the {o['label']} at {x * 100:.0f}, {y * 100:.0f} cm"}

    def api_scene_pile(self, _body):
        """Make a little pile: two wooden blocks side by side, touching, and a third lying across them."""
        bad = self._scene_check()
        if bad:
            return bad
        names = {o["name"] for o in self.scene}
        need = ["red_block", "green_block", "blue_block"]
        if not all(n in names for n in need):
            return 409, {"ok": False, "message": "the pile needs the red, green and blue blocks (Reset table brings them back)"}
        if self.skills.arm.grip_state.get("grasped") in need:
            return 409, {"ok": False, "message": "put the block I'm holding down first"}
        taken = [t for t in self._taken_spots(skip=need)]
        spot = None
        for _ in range(300):  # not too far out: lifting things off a pile needs height
            # (and well inside the camera's view, so the whole pile is seen)
            x, y = random.uniform(scene_objects.FREE_X[0], 0.40), random.uniform(-0.18, 0.15)
            if all(math.hypot(x - tx, y - ty) > 0.045 + tr + scene_objects.GAP for tx, ty, tr in taken):
                spot = (x, y)
                break
        if spot is None:
            return 409, {"ok": False, "message": "no room for a pile; remove or shuffle something first"}
        x, y = spot
        flat = [0.0, 0.0, 0.0, 1.0]
        self._set_pose("red_block", x, y - 0.0205, 0.02, flat)
        self._set_pose("green_block", x, y + 0.0205, 0.02, flat)
        self._set_pose("blue_block", x, y, 0.061, flat)  # lying across both
        self.skills.detections = {}
        self.skills.moves.clear()
        self._log("scene", "info", "Made a pile: two blocks side by side, one across them")
        return 200, {"ok": True, "message": "made a pile", "x": round(x, 3), "y": round(y, 3)}

    def api_scene_shuffle(self, _body):
        bad = self._scene_check()
        if bad:
            return bad
        held = self.skills.arm.grip_state.get("grasped") or ""
        objs = [o for o in self.scene if o["name"] != held and o.get("kind", o["name"]) in scene_objects.KINDS]
        spots = scene_objects.shuffle_spots([o.get("kind", o["name"]) for o in objs])
        if any(p is None for p in spots):
            return 409, {"ok": False, "message": "too many objects to shuffle without them touching; remove one first"}
        moved = 0
        for o, (x, y) in zip(objs, spots):
            box = scene_objects.KINDS[o.get("kind", o["name"])]["shape"] == "box"
            yaw = random.uniform(-math.pi, math.pi) if box else 0.0
            self._set_pose(o["name"], x, y, 0.0, [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)])
            moved += 1
        self.skills.detections = {}
        self._zone_used = {}
        self.skills.tray_used = [None] * len(self.skills.tray_used)  # it may have taken things out of the tray
        self.skills.moves.clear()  # nothing left to undo: everything moved
        self._log("scene", "info", f"Shuffled {moved} object(s) to new places")
        return 200, {"ok": True, "message": f"shuffled {moved} object(s)"}

    def api_demo(self, body):
        if str(body.get("action", "start")) == "stop":
            self._stop_demo()
            return 200, {"ok": True, "message": "demo stopped"}
        blocked = self._blocked()
        if blocked:
            return blocked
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



    # ---- emergency stop -------------------------------------------------------
    def _switch_arm_controller(self, on: bool):
        """
        Emergency stop: swap arm_controller (takes trajectories from anyone) for
        arm_brake (holds the joints still, listens only to us). Release swaps back;
        arm_controller then starts by holding wherever the arm is.
        """
        if not self._switch.service_is_ready():
            return False
        req = self._SwitchReq()
        req.activate_controllers = ["arm_controller"] if on else ["arm_brake"]
        req.deactivate_controllers = ["arm_brake"] if on else ["arm_controller"]
        req.strictness = self._SwitchReq.BEST_EFFORT
        self._switch.call_async(req)
        return True

    def _hold_brake(self):
        """Keep telling the brake where to hold (it ignores commands sent before it was active)."""
        if self.estop and self._brake_q is not None:
            self._brake_pub.publish(Float64MultiArray(data=list(self._brake_q)))

    def _blocked(self):
        """Every motion endpoint starts with this: refuse while the emergency stop is on."""
        if self.estop:
            return 423, {"ok": False, "estop": True,
                         "message": "Emergency stop is on. Press Release when it's safe to move again."}
        return None

    def api_estop_release(self, _body):
        if not self.estop:
            return 200, {"ok": True, "message": "not stopped"}
        self.estop = False
        self._estop_pub.publish(Bool(data=False))
        self._switch_arm_controller(True)
        self._brake_q = None
        self._log("estop", "ok", "Emergency stop released: the arm can move again")
        return 200, {"ok": True, "message": "released"}

    # ---- tasks: routines, voice commands, tidy up ------------------------------
    STEP_TYPES = {"look", "pick", "tray", "put_back", "place", "open", "grip", "move", "home", "wait", "tidy", "sort",
                  "stack", "tower", "handover", "undo", "pour", "push", "draw", "learned_push", "calibrate"}
    # Sorting zones at the front of the table: colour -> y, two slots each (x)
    SORT_ZONES = {"red": -0.25, "green": -0.12, "blue": 0.01, "other": 0.14}
    SORT_SLOTS_X = (0.21, 0.13)  # 8 cm apart: room for the hand beside a can

    def api_task(self, body):
        blocked = self._blocked()
        if blocked:
            return blocked
        steps = body.get("steps")
        if not isinstance(steps, list) or not steps or not all(isinstance(st, dict) and st.get("do") in self.STEP_TYPES for st in steps):
            return 400, {"ok": False, "message": f"steps must be a list of {{'do': one of {sorted(self.STEP_TYPES)}}}"}
        if self._task["running"] or (self.agent and self.agent.busy) or self.skills.lock.locked():
            return 409, {"ok": False, "message": "the arm is busy; stop the current job first"}
        name = str(body.get("name") or "Routine")[:60]
        self._record(steps)
        self._task = {"running": True, "name": name, "step": 0, "total": len(steps), "now": "starting", "log": [],
                      "started": time.monotonic()}
        self._task_cancel = False
        threading.Thread(target=self._run_task, args=(name, steps), daemon=True).start()
        return 200, {"ok": True, "message": f"started '{name}'"}

    def api_task_stop(self, _body):
        if not self._task["running"]:
            return 200, {"ok": True, "message": "nothing running"}
        self._task_cancel = True
        self.skills.cancel()
        return 200, {"ok": True, "message": "stopping"}

    def _task_note(self, text):
        self._task["now"] = text
        self._task["log"].append(text)

    def _find(self, target: str, skip=(), uncover=True):
        """Detection matching a name like 'egg', 'red block' or 'any' (looks first)."""
        seen = self.skills.look()
        if not seen.get("ok"):
            raise RuntimeError(seen.get("error", "can't see the table"))
        target = (target or "any").lower().strip()
        candidates = []
        for d in self.skills.detections.values():
            label = (self.object_label(d.x, d.y, top=d.height) or f"{d.color} object").lower()
            if label in self._broken_labels() or label in skip:
                continue
            if target in ("any", "anything", "something") or target in label or all(w in label for w in target.split()):
                candidates.append((d, label))
        if not candidates:
            raise RuntimeError(f"I can't see {('the ' + target) if target != 'any' else 'anything to pick up'} on the table")
        # from a pile, the top first: nothing on it, then the ones standing highest on others
        candidates.sort(key=lambda c: (c[0].covered, -c[0].base))
        d, label = candidates[0]
        if d.covered and uncover:
            self._uncover(d, label)
            return self._find(target, skip, uncover=False)
        return d, label

    def _uncover(self, d, label):
        """Lift whatever lies on top of d off the pile and set it down somewhere free."""
        tops = [t for t in self.skills.detections.values()
                if t.base > 0 and not t.covered and math.hypot(t.x - d.x, t.y - d.y) < 0.08]
        for t in sorted(tops, key=lambda t: -t.height):
            tl = (self.object_label(t.x, t.y, top=t.height) or f"{t.color} object").lower()
            self._task_note(f"Taking the {tl} off the {label} first")
            self._do_pick(t, tl, "touch")
            spot = self._free_spot()
            if spot is None:
                raise RuntimeError(f"no free space to put the {tl} down")
            r = self.skills.place_on_table(*spot)
            if not r.get("ok"):
                raise RuntimeError(r.get("error"))

    def _free_spot(self, clearance=0.035):
        """A random free place on the table, away from everything the camera saw last."""
        taken = [(o.x, o.y, max(o.length, o.width) / 2) for o in self.skills.detections.values()]
        for _ in range(300):
            x, y = random.uniform(*scene_objects.FREE_X), random.uniform(*scene_objects.FREE_Y)
            if all(math.hypot(x - tx, y - ty) > tr + 0.03 + clearance for tx, ty, tr in taken):
                return x, y
        return None

    def _broken_labels(self):
        labels = set()
        for name in self.skills.broken:
            info = next((o for o in self.scene if o["name"] == name), {})
            labels.add(info.get("label", name).lower())
        return labels

    def _do_pick(self, d, label, grip):
        force = None if grip in (None, "touch", "auto") else float(grip)
        self._task_note(f"Picking up the {label}" + (" (grip by touch)" if force is None else f" ({force:g} N)"))
        res = self.skills.pick(d.id, force)
        if not res.get("ok"):
            raise RuntimeError(res.get("error", "pick failed"))

    def _run_task(self, name, steps):
        sk = self.skills
        ok, why = True, ""
        try:
            for i, st in enumerate(steps, 1):
                if self._task_cancel or self.estop:
                    raise Cancelled()
                self._task["step"] = i
                kind = st["do"]
                if kind == "look":
                    self._task_note("Looking at the table")
                    r = sk.look()
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                elif kind == "pick":
                    d, label = self._find(st.get("target", "any"))
                    self._do_pick(d, label, st.get("grip", "touch"))
                elif kind == "tray":
                    self._task_note("Putting it in the tray")
                    r = sk.place_in_tray()
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                elif kind == "put_back":
                    self._task_note("Putting it back")
                    r = sk.put_back()
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                elif kind == "place":
                    x, y = float(st["x"]), float(st["y"])
                    self._task_note(f"Putting it down at {x * 100:.0f}, {y * 100:.0f} cm")
                    r = sk.place_on_table(x, y)
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                elif kind == "open":
                    self._task_note("Opening the hand")
                    sk.open_gripper(80)
                elif kind == "grip":
                    f = float(st.get("force_n", 3.0))
                    self._task_note(f"Gripping with {f:g} N")
                    sk.grip(f)
                elif kind == "move":
                    self._task_note(f"Moving to {st['x'] * 100:.0f}, {st['y'] * 100:.0f}, {st['z'] * 100:.0f} cm")
                    r = sk.move_to(float(st["x"]), float(st["y"]), float(st["z"]),
                                   float(st.get("roll", 0)), float(st.get("pitch", 0)), float(st.get("yaw", 0)))
                    if not r.get("ok"):
                        raise RuntimeError(r.get("message", "can't move there"))
                elif kind == "sort":
                    self._sort()
                elif kind == "stack":
                    self._stack(st.get("target", "any"), st.get("on", "any"))
                elif kind == "tower":
                    self._tower()
                elif kind == "handover":
                    if st.get("target") and not sk.held:
                        d, label = self._find(st["target"])
                        self._do_pick(d, label, "touch")
                    self._task_note("Holding it out for you: pull it to take it")
                    r = sk.handover()
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                elif kind == "calibrate":
                    d, label = self._find(st.get("target", "red block"))
                    self._task_note(f"Calibrating the camera with the {label}")
                    r = sk.calibrate_camera(d.id)
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                elif kind == "learned_push":
                    d, label = self._find(st.get("target", "any"))
                    name = next((o["name"] for o in self.scene if o["label"].lower() == label), None)
                    if name is None:
                        raise RuntimeError("the learned push needs the simulator's object positions")
                    x = d.x + float(st["dx"]) if "dx" in st else float(st["x"])
                    y = d.y + float(st["dy"]) if "dy" in st else float(st["y"])
                    self._task_note(f"Pushing the {label} with the trained brain")

                    def where(n=name):
                        with self._lock:
                            b = self._blocks[n]
                        return b["x"], b["y"]
                    r = sk.learned_push(d.id, x, y, where, brain=st.get("brain", "ppo"))
                    self._last_push = r
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                elif kind == "draw":
                    pad = self._pad()
                    if pad is None:
                        raise RuntimeError("there's no drawing pad on the table (Objects → Set up for drawing)")
                    if st.get("text"):
                        strokes, what = drawing.text_strokes(str(st["text"])), f"Writing “{str(st['text']).upper()}”"
                    else:
                        shape = str(st.get("shape", "star"))
                        strokes, what = drawing.shape_strokes(shape), f"Drawing a {shape}"
                    held = (sk.held or {}).get("label") or ""
                    if "marker" not in held and "pen" not in held:
                        d, label = self._find("marker")
                        self._do_pick(d, label, "touch")
                    self._task_note(what)
                    r = sk.draw(strokes, pad)
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                    if st.get("put_back", True):
                        self._task_note("Putting the pen back")
                        r = sk.put_back()
                        if not r.get("ok"):
                            raise RuntimeError(r.get("error"))
                elif kind == "push":
                    d, label = self._find(st.get("target", "any"))
                    if "dx" in st or "dy" in st:  # relative: "push it 10 cm left"
                        x, y = d.x + float(st.get("dx", 0)), d.y + float(st.get("dy", 0))
                    else:
                        x, y = float(st["x"]), float(st["y"])
                    self._task_note(f"Pushing the {label} to {x * 100:.0f}, {y * 100:.0f} cm")
                    r = sk.push(d.id, x, y)
                    self._last_push = r
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                elif kind == "pour":
                    if st.get("target") and not sk.held:
                        d, label = self._find(st["target"])
                        self._do_pick(d, label, "touch")
                    if "x" in st and "y" in st:
                        px, py, where = float(st["x"]), float(st["y"]), f"at {float(st['x']) * 100:.0f}, {float(st['y']) * 100:.0f} cm"
                    else:
                        from arm_control.skills import TRAY
                        px, py, where = TRAY[0], TRAY[1], "into the tray"
                    self._task_note(f"Pouring it out {where}")
                    r = sk.pour(px, py)
                    if not r.get("ok"):
                        raise RuntimeError(r.get("error"))
                    if st.get("target") and st.get("put_back", True):
                        self._task_note("Putting it back")
                        r = sk.put_back()
                        if not r.get("ok"):
                            raise RuntimeError(r.get("error"))
                elif kind == "undo":
                    self._task_note("Undoing the last move")
                    self._undo()
                elif kind == "home":
                    self._task_note("Going home")
                    sk.home()
                elif kind == "wait":
                    secs = min(max(float(st.get("seconds", 1)), 0), 60)
                    self._task_note(f"Waiting {secs:g} s")
                    end = time.monotonic() + secs
                    while time.monotonic() < end:
                        if self._task_cancel or self.estop:
                            raise Cancelled()
                        time.sleep(0.1)
                elif kind == "tidy":
                    self._tidy()
            sk.home()
        except Cancelled:
            ok, why = False, "stopped"
        except (RuntimeError, KeyError, ValueError) as e:
            ok, why = False, str(e)
        finally:
            self._task["running"] = False
            self._task["now"] = "done" if ok else f"stopped: {why}"
            self.stats.record("task", name=name, ok=ok,
                              seconds=round(time.monotonic() - self._task.get("started", time.monotonic()), 1))
            if ok:
                self._log("task", "ok", f"Finished '{name}'")
            elif why != "stopped":
                self._log("task", "warn", f"'{name}' stopped: {why}")
            else:
                self._log("task", "info", f"'{name}' stopped")

    def _tidy(self):
        """Put everything that isn't broken into the tray, gripping each by touch, until it's full."""
        moved, skipped = 0, set()
        while not (self._task_cancel or self.estop):
            if self.skills.tray_free() == 0:
                self._task_note("The tray is full")
                break
            try:
                d, label = self._find("any", skip=skipped)
            except RuntimeError:
                break  # nothing left
            self._do_pick(d, label, "touch")
            self._task_note(f"Putting the {label} in the tray")
            r = self.skills.place_in_tray()
            if not r.get("ok"):
                # e.g. too tall to reach into the free spot: leave it where it was, carry on
                self._task_note(f"Can't put the {label} in the tray ({r.get('error')}); putting it back")
                back = self.skills.put_back()
                if not back.get("ok"):
                    raise RuntimeError(r.get("error"))
                skipped.add(label)
                continue
            moved += 1
        if self._task_cancel or self.estop:
            raise Cancelled()
        self._task_note(f"Tidied {moved} thing(s)")

    @staticmethod
    def colour_group(color: str) -> str:
        return {"red": "red", "orange": "red", "pink": "red", "green": "green", "cyan": "green",
                "blue": "blue", "purple": "blue"}.get(color, "other")

    def sort_slots(self):
        return [(c, x, y) for c, y in self.SORT_ZONES.items() for x in self.SORT_SLOTS_X]

    def _sort(self):
        """Sort everything on the table into the colour zones at the front (two places per colour)."""
        moved, skipped = 0, set()
        while not (self._task_cancel or self.estop):
            seen = self.skills.look()
            if not seen.get("ok"):
                raise RuntimeError(seen.get("error", "can't see the table"))
            todo = []
            for d in self.skills.detections.values():
                label = (self.object_label(d.x, d.y, top=d.height) or f"{d.color} object").lower()
                in_zone = any(math.hypot(d.x - x, d.y - y) < 0.045 for _, x, y in self.sort_slots())
                if in_zone or label in self._broken_labels() or label in skipped:
                    continue
                todo.append((d, label))
            if not todo:
                break
            d, label = todo[0]
            group = self.colour_group(d.color)
            free = [(x, y) for c, x, y in self.sort_slots() if c == group and (x, y) not in self._zone_used]
            if not free:
                self._task_note(f"The {group} area is full; leaving the {label}")
                skipped.add(label)
                continue
            self._do_pick(d, label, "touch")
            self._task_note(f"Putting the {label} in the {group} area")
            for x, y in free:  # a place can be too tight next to a big neighbour: try the next one
                r = self.skills.place_on_table(x, y)
                if r.get("ok"):
                    self._zone_used[(x, y)] = label  # same (x, y) objects as sort_slots(), so lookups match
                    moved += 1
                    break
            else:
                self._task_note(f"No safe place for the {label} in the {group} area; putting it back")
                back = self.skills.put_back()
                if not back.get("ok"):
                    raise RuntimeError(f"couldn't place the {label}: {r.get('error')}")
                skipped.add(label)
        if self._task_cancel or self.estop:
            raise Cancelled()
        self._task_note(f"Sorted {moved} thing(s) by colour")

    def _base(self, target, exclude_label=None):
        """A detection to stack onto (no new look: the arm may be holding something)."""
        target = (target or "any").lower()
        for d in self.skills.detections.values():
            label = (self.object_label(d.x, d.y, top=d.height) or f"{d.color} object").lower()
            if label == exclude_label or label in self._broken_labels():
                continue
            if target in ("any", "anything") or target in label or all(w in label for w in target.split()):
                return d, label
        raise RuntimeError(f"I can't see {'the ' + target if target != 'any' else 'anything'} to stack on")

    def _stack(self, target, on):
        d, label = self._find(target)
        base, base_label = self._base(on, exclude_label=label)  # find it before picking (same look)
        if not self.skills.can_stack_on(base):  # check BEFORE picking anything up
            raise RuntimeError(f"the {base_label} has a round top; nothing would stay on it")
        self._do_pick(d, label, "touch")
        self._task_note(f"Stacking the {label} on the {base_label}")
        r = self.skills.place_on(base)
        if not r.get("ok"):
            self.skills.put_back()  # don't leave it dangling
            raise RuntimeError(r.get("error"))

    def _tower(self):
        """Stack every wooden block on the first one (looking again before each pick)."""
        seen = self.skills.look()
        if not seen.get("ok"):
            raise RuntimeError(seen.get("error", "can't see the table"))
        blocks = [(d, (self.object_label(d.x, d.y, top=d.height) or "").lower()) for d in self.skills.detections.values()]
        blocks = [(d, l) for d, l in blocks if "block" in l and l not in self._broken_labels()]
        if len(blocks) < 2:
            raise RuntimeError("I need at least two blocks to build a tower")
        base, base_label = blocks[0]
        labels = [l for _, l in blocks[1:]]
        top_z, built = base.height, 1
        from arm_control.perception import Detection
        for label in labels:
            if self._task_cancel or self.estop:
                raise Cancelled()
            d, label = self._find(label)  # fresh look: positions change as we build
            self._do_pick(d, label, "touch")
            self._task_note(f"Putting the {label} on the tower ({built + 1} high)")
            top = Detection(id=-2, x=base.x, y=base.y, height=top_z, length=base.length, width=base.width,
                            yaw=base.yaw, round=False, partial=False, color="", rgb=(0, 0, 0), bbox=(0, 0, 0, 0),
                            pixels=0, shape="box")
            r = self.skills.place_on(top)
            if not r.get("ok"):
                self.skills.put_back()
                raise RuntimeError(r.get("error"))
            top_z += d.height
            built += 1
        self._task_note(f"Built a tower {built} blocks high")

    def _undo(self):
        last = self.skills.moves[-1] if self.skills.moves else None
        r = self.skills.undo()
        if not r.get("ok"):
            raise RuntimeError(r.get("error"))
        if last and last["kind"] == "table":  # free a sorting slot it may have used
            self._zone_used.pop(tuple(round(v, 3) for v in last["to"]), None)
            self._zone_used.pop(last["to"], None)

    def api_handover_pull(self, _body):
        """Simulator: play the person taking the object, by pulling it towards the front of the table."""
        name = self.skills.arm.grip_state.get("grasped")
        if not self.skills.handover_waiting or not name:
            return 409, {"ok": False, "message": "I'm not holding anything out right now"}
        # gripper_sim pushes on whatever it holds: towards the person, a bit down, for 0.7 s
        if not hasattr(self, "_pull_pub"):
            self._pull_pub = self.create_publisher(Float64MultiArray, "/gripper/pull", 10)
        if self._pull_pub.get_subscription_count() == 0:
            return 503, {"ok": False, "message": "the simulator isn't running"}
        self._pull_pub.publish(Float64MultiArray(data=[12.0, 0.0, -4.0, 0.7]))
        return 200, {"ok": True, "message": "pulling"}

    def api_memory_forget(self, _body):
        self.skills.forget_memory()
        return 200, {"ok": True, "message": "forgot every learned grip"}

    # ---- teach by showing ------------------------------------------------------
    def _record(self, steps):
        if self._recording is None:
            return
        self._flush_pose()
        self._recording.extend(dict(st) for st in steps)

    def _flush_pose(self):
        if self._rec_pose is not None and self._recording is not None:
            self._recording.append(self._rec_pose)
        self._rec_pose = None

    def _record_tick(self):
        # a teleop / controller move becomes a step once the commands stop for 0.7 s
        if self._rec_pose is not None and time.monotonic() - self._rec_pose_t > 0.7:
            self._flush_pose()

    def api_record(self, body):
        if body.get("action") == "start":
            self._recording, self._rec_pose = [], None
            return 200, {"ok": True, "message": "recording: do things and they become steps"}
        if self._recording is None:
            return 200, {"ok": False, "message": "not recording", "steps": []}
        self._flush_pose()
        steps, self._recording = self._recording, None
        return 200, {"ok": True, "message": f"recorded {len(steps)} step(s)", "steps": steps}

    def api_settings(self, body):
        if "careful" in body:
            self.skills.set_speed(bool(body["careful"]))
        return 200, {"ok": True, "careful": self.skills.careful}

    def api_project(self, body):
        """Table point (base_link) under camera pixel (u, v)."""
        from arm_control.kinematics import camera_pose
        from arm_control.perception import pixel_to_table

        sk = self.skills
        q = sk.last_look_q if body.get("view") == "look" and sk.last_look_q else (list(sk.arm.q) if sk.arm.q else None)
        if q is None or sk._info is None:
            return 503, {"ok": False, "message": "no camera yet"}
        try:
            p = pixel_to_table(float(body["u"]), float(body["v"]), sk._info, camera_pose(q))
        except (KeyError, TypeError, ValueError):
            return 400, {"ok": False, "message": "need u, v"}
        if p is None:
            return 200, {"ok": False, "message": "that's not on the table"}
        return 200, {"ok": True, "x": p[0], "y": p[1]}

    def object_jpeg(self, oid: int):
        """Crop of one object from the last look's picture."""
        d = self.skills.detections.get(oid)
        rgb = self.skills.last_look_rgb
        if d is None or rgb is None:
            return None
        x, y, w, h = d.bbox
        pad = 10
        crop = rgb[max(0, y - pad): y + h + pad, max(0, x - pad): x + w + pad]
        return _jpeg(crop, quality=85)

    # ---- activity log (notifications + history) --------------------------------
    def object_label(self, x, y, radius=0.05, top=None):
        """
        Friendly name of the scene object at (x, y), e.g. 'egg', or None.
        top: the height the camera measured there; with things stacked, that
        picks the one on top (the one it can see) rather than any of the pile.
        """
        with self._lock:
            poses = dict(self._blocks)
            sizes = {o["name"]: o.get("height", 0.04) for o in self.scene}
        best, dist = None, radius
        for name, p in poses.items():
            d = math.hypot(p["x"] - x, p["y"] - y)
            if top is not None and d < radius:  # stacked: compare tops too
                d += abs(p["z"] + sizes.get(name, 0.04) / 2 - top)
            if d < dist:
                best, dist = name, d
        if best is None:
            return None
        info = next((o for o in self.scene if o["name"] == best), {})
        return info.get("label", best.replace("_", " "))

    def _log(self, kind, level, text, **data):
        with self._chat_lock:
            self._activity_n += 1
            self._activity.append((self._activity_n, {"kind": kind, "level": level, "text": text,
                                                       "time": time.time(), **data}))
            del self._activity[:-300]

    def _on_skill_event(self, kind, data):
        """Turn a skill report into a friendly sentence for notifications."""
        label = data.get("label") or (self.object_label(data["x"], data["y"]) if "x" in data else None)
        thing = f"the {label}" if label else "the object"
        if kind in ("picked", "pick_failed", "handed_over"):
            self.stats.record(kind, label=label, force_n=data.get("force_n"), slips=data.get("slips"))
        elif kind == "broken":
            info = next((o for o in self.scene if o["name"] == data["name"]), {})
            self.stats.record(kind, label=info.get("label", data["name"]))
        elif kind == "placed":
            self.stats.record(kind, place=data.get("kind"))
        if kind == "picked":
            width = f", {data['width_mm']:.0f} mm wide" if data.get("width_mm") else ""
            self._log(kind, "ok", f"Picked up {thing} with {data['force_n']:g} N{width}")
        elif kind == "pick_failed":
            self._log(kind, "warn", f"Couldn't pick up {thing}: {data.get('reason', '')}")
        elif kind == "placed":
            k = data.get("kind")
            self._log(kind, "ok", "Put it in the tray" if k == "tray" else "Stacked it" if k == "stack" else "Put it down on the table")
        elif kind == "broken":
            info = next((o for o in self.scene if o["name"] == data["name"]), {})
            self._log(kind, "bad", f"The {info.get('label', data['name'])} broke: squeezed too hard")
        elif kind == "handover":
            self._log(kind, "info", f"Holding out the {data.get('label') or 'object'}: pull it to take it")
        elif kind == "calibrated":
            self._log(kind, "ok", f"Camera calibrated: it was off by {data['mm'][0]:+.0f}, {data['mm'][1]:+.0f} mm; corrected from now on")
        elif kind == "drew":
            self._log(kind, "ok", "Finished drawing")
        elif kind == "pushed":
            self._log(kind, "ok", f"Pushed the {data.get('label') or 'object'} {data.get('cm', '')} cm")
        elif kind == "pouring":
            self._log(kind, "info", f"Pouring out the {data.get('label') or 'object'}")
        elif kind == "handed_over":
            self._log(kind, "ok", f"Handed over the {data.get('label') or 'object'}")
        elif kind == "looked":
            self._log(kind, "info", f"Looked at the table: {data['count']} object(s)")

    def api_activity(self, query):
        try:
            after = int(query.get("after", ["0"])[0])
        except ValueError:
            after = 0
        with self._chat_lock:
            return 200, {"events": [{"n": n, **e} for n, e in self._activity if n > after], "last": self._activity_n}

    def api_inspect(self, body):
        """What is at pixel (u, v) of the camera image? view='look' uses the last look, 'live' a fresh frame."""
        from arm_control.kinematics import camera_pose
        from arm_control.perception import detect_objects

        try:
            u, v = float(body["u"]), float(body["v"])
        except (KeyError, TypeError, ValueError):
            return 400, {"ok": False, "message": "need u, v (pixels)"}
        sk = self.skills
        if body.get("view") == "look" and sk.detections:
            dets = list(sk.detections.values())
        else:
            if sk._rgb is None or sk._depth is None or sk._info is None or not sk.arm.q:
                return 503, {"ok": False, "message": "no camera image yet"}
            dets = detect_objects(sk._rgb.copy(), sk._depth.copy(), sk._info, camera_pose(list(sk.arm.q)))

        def gap(d):  # 0 inside the box, else distance to it in pixels
            x, y, w, h = d.bbox
            return math.hypot(max(x - u, 0, u - x - w), max(y - v, 0, v - y - h))

        hit = min(dets, key=gap, default=None)
        if hit is None or gap(hit) > 25:
            return 200, {"ok": False, "message": "no object there"}
        name = self.object_label(hit.x, hit.y)
        info = next((o for o in self.scene if o.get("label") == name), {})
        return 200, {"ok": True, "label": name, "fragile": info.get("fragile"), **hit.summary()}

    def api_skill(self, body):
        """One-click actions that don't need the AI. Runs until the arm is done."""
        blocked = self._blocked()
        if blocked:
            return blocked
        if self.agent and self.agent.busy:
            return 409, {"ok": False, "message": "the assistant is working; press Stop first"}
        if self._task["running"]:
            return 409, {"ok": False, "message": f"busy with '{self._task['name']}'; stop it first"}
        action = body.get("action")
        sk = self.skills
        try:
            if action == "pick_at":
                force = body.get("force_n")
                label = self.object_label(float(body["x"]), float(body["y"]))
                self._record([{"do": "pick", "target": label or "any", "grip": "touch" if force is None else float(force)}])
                res = sk.pick_at(float(body["x"]), float(body["y"]), None if force is None else float(force))
            elif action == "tray":
                self._record([{"do": "tray"}])
                res = sk.place_in_tray()
            elif action == "put_back":
                self._record([{"do": "put_back"}])
                res = sk.put_back()
            elif action == "look":
                res = sk.look()
                res.pop("image_b64", None)
            elif action == "home":
                res = sk.home()
            else:
                return 400, {"ok": False, "message": f"unknown action {action!r}"}
        except (KeyError, TypeError, ValueError):
            return 400, {"ok": False, "message": "missing or bad numbers"}
        except Cancelled:
            return 200, {"ok": False, "message": "stopped"}
        return 200, {"ok": bool(res.get("ok")), "message": res.get("error") or "done", **{k: v for k, v in res.items() if k != "objects"}}

    # ---- scene, camera and chat endpoints ------------------------------------
    def api_scene(self):
        return 200, self.scene


    def camera_frame_jpeg(self, after: int, timeout: float = 2.0):
        """Wait for a camera frame newer than `after`; returns (frame_no, jpeg) with one encode per frame."""
        sk = self.skills
        with sk.frame_cond:
            sk.frame_cond.wait_for(lambda: sk.frame_no > after, timeout=timeout)
            n = sk.frame_no
        cached = getattr(self, "_jpeg_cache", (None, None))
        if cached[0] != n:
            rgb = sk.latest_image()
            if rgb is None:
                return n, None
            cached = (n, _jpeg(rgb, quality=75))
            self._jpeg_cache = cached
        return cached

    def camera_jpeg(self):
        rgb = self.skills.latest_image()
        return None if rgb is None else _jpeg(rgb)


    def annotated_jpeg(self):
        b64 = self.skills.last_image_b64
        return None if b64 is None else base64.standard_b64decode(b64)


    def _chat_emit(self, event: dict):
        with self._chat_lock:
            self._chat_n += 1
            self._chat_events.append((self._chat_n, event))
            del self._chat_events[:-2000]  # keep memory bounded


    def api_chat_get(self, query):
        try:
            after = int(query.get("after", ["0"])[0])
        except ValueError:
            after = 0
        with self._chat_lock:
            events = [{"n": n, **e} for n, e in self._chat_events if n > after]
            last = self._chat_n
        return 200, {
            "events": events,
            "last": last,
            "available": self.agent is not None,
            "unavailable_reason": None if self.agent else f"the anthropic package is missing ({_AGENT_IMPORT_ERROR}); run: pip3 install --user anthropic",
            "busy": bool(self.agent and self.agent.busy),
            "has_key": bool(self.agent and self.agent.has_credentials()),
            "key_source": self.agent.key_source if self.agent else None,
            "model": MODEL,
        }


    def api_chat_post(self, body):
        if not self.agent:
            return 503, {"ok": False, "message": "AI chat unavailable: pip3 install --user anthropic"}
        text = str(body.get("text", "")).strip()
        if not text:
            return 400, {"ok": False, "message": "empty message"}
        blocked = self._blocked()
        if blocked:
            return blocked
        if self.agent.busy:
            return 409, {"ok": False, "message": "still working on the last request (press Stop to interrupt)"}
        self._chat_emit({"type": "user", "text": text})
        self.agent.busy = True
        threading.Thread(target=self.agent.run, args=(text,), daemon=True).start()
        return 200, {"ok": True}


    def api_chat_stop(self, _body):
        if self.agent:
            self.agent.stop()
        return 200, {"ok": True, "message": "stopping"}


    def api_chat_reset(self, _body):
        if self.agent:
            if self.agent.busy:
                return 409, {"ok": False, "message": "stop the current request first"}
            self.agent.reset()
        with self._chat_lock:
            self._chat_events.clear()
        self._chat_emit({"type": "reset"})
        return 200, {"ok": True}


    def api_chat_key(self, body):
        if not self.agent:
            return 503, {"ok": False, "message": "AI chat unavailable"}
        key = str(body.get("key", "")).strip()
        if not key.startswith("sk-ant-"):
            return 400, {"ok": False, "message": "that doesn't look like an Anthropic API key (sk-ant-...)"}
        remember = bool(body.get("remember", True))
        try:
            self.agent.set_api_key(key, remember=remember)
        except OSError as e:
            self.agent.set_api_key(key, remember=False)
            return 200, {"ok": True, "message": f"Key in use, but couldn't save it ({e}); paste it again after a restart"}
        return 200, {"ok": True, "message": "Key saved on this computer. You won't need to paste it again."
                     if remember else "Key in use until Yoru Arm restarts (not saved)."}

    def api_chat_key_forget(self, _body):
        if not self.agent:
            return 503, {"ok": False, "message": "AI chat unavailable"}
        self.agent.forget_api_key()
        left = " (the ANTHROPIC_API_KEY variable is still set)" if self.agent.key_source == "environment" else ""
        return 200, {"ok": True, "message": "Saved key deleted" + left}


def make_handler(node: WebControlNode, web_root: str, mesh_root: str):
    routes_get = {"/api/state": node.api_state, "/api/topics": node.api_topics, "/api/robot": node.api_robot,
                  "/api/scene": node.api_scene, "/api/scene/kinds": node.api_scene_kinds,
                  "/api/stats": node.api_stats, "/api/ink": node.api_ink, "/api/phone": node.api_phone}
    images = {"/api/camera.jpg": node.camera_jpeg, "/api/camera/annotated.jpg": node.annotated_jpeg}
    routes_post = {
        "/api/pose": node.api_pose, "/api/joints": node.api_joints, "/api/stop": node.api_stop,
        "/api/gripper": node.api_gripper, "/api/home": node.api_home,
        "/api/reset_blocks": node.api_reset_blocks, "/api/demo": node.api_demo,
        "/api/chat": node.api_chat_post, "/api/chat/stop": node.api_chat_stop,
        "/api/chat/reset": node.api_chat_reset, "/api/chat/key": node.api_chat_key,
        "/api/chat/key/forget": node.api_chat_key_forget,
        "/api/inspect": node.api_inspect, "/api/skill": node.api_skill,
        "/api/estop/release": node.api_estop_release,
        "/api/task": node.api_task, "/api/task/stop": node.api_task_stop,
        "/api/record": node.api_record, "/api/settings": node.api_settings, "/api/project": node.api_project,
        "/api/handover/pull": node.api_handover_pull, "/api/memory/forget": node.api_memory_forget,
        "/api/scene/add": node.api_scene_add, "/api/scene/remove": node.api_scene_remove,
        "/api/scene/shuffle": node.api_scene_shuffle, "/api/scene/pile": node.api_scene_pile,
        "/api/scene/place": node.api_scene_place,
        "/api/scene/drawing": node.api_scene_drawing, "/api/ink/clear": node.api_ink_clear,
        "/api/desk/scan": node.api_desk_scan, "/api/desk/copy": node.api_desk_copy,
        "/api/realism": node.api_realism, "/api/stats/clear": node.api_stats_clear,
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
            url = urlparse(self.path)
            path = url.path
            if path in routes_get:
                return self._json(*routes_get[path]())
            if path == "/api/chat":
                return self._json(*node.api_chat_get(parse_qs(url.query)))
            if path == "/api/activity":
                return self._json(*node.api_activity(parse_qs(url.query)))
            if path.startswith("/api/objects/") and path.endswith(".jpg"):
                try:
                    data = node.object_jpeg(int(path[len("/api/objects/"):-4]))
                except ValueError:
                    data = None
                if data is None:
                    return self._json(404, {"message": "no such object in the last look"})
                return self._send(200, data, "image/jpeg")
            if path == "/api/camera/stream":
                return self._mjpeg()
            if path in images:
                data = images[path]()
                if data is None:
                    return self._json(404, {"message": "no image yet"})
                return self._send(200, data, "image/jpeg")
            if path.startswith("/meshes/"):
                return self._file(mesh_root, path[len("/meshes/"):], cache=True)
            return self._file(web_root, "index.html" if path in ("", "/") else path.lstrip("/"))

        def _mjpeg(self):
            """Push camera frames to the browser as they arrive (multipart/x-mixed-replace)."""
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            n = 0
            try:
                while True:
                    n, data = node.camera_frame_jpeg(n)
                    if data is None:
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(data)).encode() + b"\r\n\r\n" + data + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass  # the page closed or switched away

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


TLS_DIR = os.path.expanduser("~/.config/yoru_arm/tls")


def tls_context():
    """A self-made certificate for the https server (phones warn about it once)."""
    import ssl

    cert, key = os.path.join(TLS_DIR, "cert.pem"), os.path.join(TLS_DIR, "key.pem")
    if not (os.path.exists(cert) and os.path.exists(key)):
        os.makedirs(TLS_DIR, exist_ok=True)
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "3650",
                        "-subj", "/CN=Yoru Arm", "-keyout", key, "-out", cert], check=True, capture_output=True)
        os.chmod(key, 0o600)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(cert, key)
    return ctx


def lan_ip():
    """This computer's address on the Wi-Fi (the Windows side when running in WSL), or None."""
    try:  # WSL: ask Windows
        out = subprocess.run(["ipconfig.exe"], capture_output=True, text=True, timeout=5).stdout
        block = None
        for line in out.splitlines():
            if line and not line.startswith(" "):
                block = line
            elif block and ("Wi-Fi" in block or "Wireless" in block or "Ethernet adapter Ethernet" in block) \
                    and "IPv4" in line and "vEthernet" not in block:
                ip = line.split(":")[-1].strip()
                if not ip.startswith("169.254"):
                    return ip
    except (OSError, subprocess.SubprocessError):
        pass
    import socket

    try:  # plain Linux: the address used to reach the outside world
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sk:
            sk.connect(("192.168.1.1", 80))
            return sk.getsockname()[0]
    except OSError:
        return None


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
    node.get_logger().info(f"Yoru Arm on http://localhost:{port}")
    # The same app over https: phones only let secure pages read their tilt sensors
    https_port = node.get_parameter("https_port").value
    secure = None
    if https_port:
        try:
            secure = ThreadingHTTPServer((host, https_port), make_handler(node, web_root, mesh_root))
            secure.daemon_threads = True
            secure.socket = tls_context().wrap_socket(secure.socket, server_side=True)
            threading.Thread(target=secure.serve_forever, daemon=True).start()
            node.get_logger().info(f"... and https://localhost:{https_port} (for phones)")
        except (OSError, subprocess.SubprocessError) as e:
            node.get_logger().warn(f"no https server: {e}")
            secure = None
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
        if secure:
            secure.shutdown()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
