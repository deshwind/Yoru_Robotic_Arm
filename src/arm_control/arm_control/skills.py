"""
skills: the robot's "abilities", built from the lower-level pieces.

    look()                      move above the table, take a picture, find objects
    pick(object_id, force_n)    grab one of the objects found by look(), squeezing
                                with force_n newtons per finger, or force_n=None:
                                "grip by touch", find the lightest grip that holds
    place_in_tray() / place_on_table(x, y)
    move_to(...), open_gripper(), grip(force_n), home(), status()

Each skill returns a plain dict saying what happened (including the flex
sensor readings), so a person, a script or the AI chat can decide what to do
next. The AI agent (agent.py) calls exactly these.

Needs an already-spinning node (web_control runs a MultiThreadedExecutor).
"""

from __future__ import annotations

import json
import math
import re
import os
import threading
import time
from typing import Callable, Dict, List, Optional

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Empty, String

from arm_control.arm_client import ArmClient, Cancelled
from arm_control.kinematics import SCAN_POSE, camera_pose, forward_kinematics, home_joints, solve_pose
from arm_control.planning import Obstacle, Planner
from arm_control.realism import Realism
from arm_control.perception import Detection, annotate, detect_objects, grasp_plan, image_to_base64, pixel_to_table

TRAY = (0.08, 0.36)  # tray centre (base_link); 24 cm square
# The tray (inside 23 x 23 cm) has room for four things, one per quarter, with
# space for the open fingers between each thing and the walls.
TRAY_SPOTS = [(-0.06, -0.06), (0.06, -0.06), (-0.06, 0.06), (0.06, 0.06)]
TRAY_FLOOR = 0.006
MEMORY_FILE = os.path.expanduser("~/.config/yoru_arm/objects.json")
HANDOVER_POSE = (0.38, -0.12, 0.26)  # in front of the arm, where a person can reach it
GRIP_FRICTION = 1.0  # assumed pad friction, for the rough weight estimate (matches the simulator)
MAX_GRIP_WIDTH = 0.074  # widest thing the fingers can get around (80 mm open, minus margin)
CAMERA = "/wrist_camera"


def memory_key(label: str) -> str:
    """'egg 2' learns and uses the same grip as 'egg'."""
    return re.sub(r" \d+$", "", label or "")


def grip_yaws(d: Detection, yaw: float) -> List[float]:
    """
    Hand turns that grip `d` the same way: turned half round always works
    (same two faces); a quarter turn too if it's square or round.
    """
    wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi  # noqa: E731
    turns = [math.pi]
    if d.round or abs(d.length - d.width) < 0.008:
        turns = [math.pi / 2, -math.pi / 2, math.pi]
    return [yaw] + [wrap(yaw + t) for t in turns]


class RobotSkills:
    def __init__(self, node: Node, arm: Optional[ArmClient] = None):
        self.node = node
        self.arm = arm or ArmClient(node, max_speed=1.0, spin=False)
        self.lock = threading.Lock()  # one skill at a time
        self.detections: Dict[int, Detection] = {}
        self.last_look_time = 0.0
        self.last_image_b64: Optional[str] = None  # annotated JPEG of the last look
        self.held: Optional[dict] = None  # what the gripper is holding (from pick)
        self.careful = False
        self.handover_waiting = False
        self.broken: List[str] = []  # objects reported broken by the simulator
        self.tray_used = [None] * len(TRAY_SPOTS)  # what sits in each tray spot
        self.last_pick_xy: Optional[tuple] = None  # where the held object came from ("put it back")
        # notify(kind, data): tells the UI what happened (picked, placed, pick_failed, broken, looked)
        self.notify = lambda kind, data: None
        # name_of(x, y) -> "egg" etc. (web_control knows names in the simulator; None otherwise)
        self.name_of = lambda x, y, top=None: None
        # Collision checking: the arm plans round the objects on the table.
        # obstacles_fn (set by web_control in the simulator) gives exact object
        # positions; without it the last camera look is used.
        self.obstacles_fn: Optional[Callable[[], list]] = None
        self.drawing = False  # while the pen is going over the paper
        self.realism = Realism("perfect")  # realism.py: noise and calibration errors, on purpose
        self.coping = True  # with realism on: look again from close up before every grip
        self.last_grasp_true = None  # where the fingers really closed (x, y), for experiments
        self.camera_correction = (0.0, 0.0)  # from calibrate_camera(): taken off every detection (m)
        self.pouring: Optional[dict] = None  # while tipped over: what and where (the 3D view draws the stream)
        self.arm.planner = Planner()
        self.arm.world_update = self._update_world
        self.memory = self._load_memory()  # label -> what worked last time
        self.moves: List[dict] = []  # every completed move, newest last (for undo)
        self.grip_memory: Dict[str, dict] = {}  # label -> how it was gripped last time
        self.last_look_rgb: Optional[np.ndarray] = None  # raw picture of the last look (for object cards)
        self.last_look_q: Optional[list] = None  # arm joints when that picture was taken
        self._rgb = self._depth = self._info = None
        self._rgb_time = 0.0
        self.frame_no = 0  # counts camera frames, for the live stream
        self.frame_cond = threading.Condition()
        node.create_subscription(Image, f"{CAMERA}/image_raw", self._on_rgb, qos_profile_sensor_data)
        node.create_subscription(Image, f"{CAMERA}/depth/image_raw", self._on_depth, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, f"{CAMERA}/camera_info", self._on_info, qos_profile_sensor_data)
        node.create_subscription(String, "/objects/broken", self._on_broken, 10)
        self._reset_pub = node.create_publisher(Empty, "/objects/reset", 10)

    # ------------------------------------------------------------- sensors
    def _on_rgb(self, msg: Image):
        self._rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        self._rgb_time = time.monotonic()
        with self.frame_cond:  # wake up anyone streaming the camera
            self.frame_no += 1
            self.frame_cond.notify_all()

    def _on_depth(self, msg: Image):
        self._depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)

    def _on_info(self, msg: CameraInfo):
        self._info = list(msg.k)

    def _on_broken(self, msg: String):
        if msg.data not in self.broken:
            self.broken.append(msg.data)
            self.notify("broken", {"name": msg.data})

    # ------------------------------------------------------------- moving safely
    def _fingers_fit(self, d: Detection, x, y, z, yaw) -> bool:
        """Would the open fingers, going down at this hand turn, land clear of everything but `d`?"""
        planner = self.arm.planner
        if planner is None:
            return True
        ik = solve_pose(x, y, z, 0.0, 0.0, yaw, seed=self.arm.q)
        if not ik.success:
            return False
        self._update_world()
        saved, planner.finger_y = planner.finger_y, 0.04  # wide open on the way down
        try:
            allow = planner.names_near([(d.x, d.y)], 0.025)  # the object itself
            return planner.in_collision(ik.joints, parts_vs_objects=("fingers",), allow=allow, margin=0.003) is None
        finally:
            planner.finger_y = saved

    def name_of_entity(self, name: str) -> str:
        """'soda can' for the simulator's 'can' (obstacle names are model names)."""
        return getattr(self, "entity_labels", {}).get(name, name.replace("_", " "))

    def _update_world(self):
        """Tell the planner what's on the table, what's held, and how open the fingers are."""
        if self.obstacles_fn is not None:
            obstacles = self.obstacles_fn()
        else:
            held_id = self.held["id"] if self.held else None
            obstacles = [Obstacle(f"{d.color} object #{d.id}", (d.x, d.y), d.length / 2, d.width / 2,
                                  d.height - d.base, z0=d.base, yaw=d.yaw)
                         for d in self.detections.values() if d.id != held_id]
        held = (self.held["grasp_z"], self.held.get("width", 0.04) / 2) if self.held else None
        opening = self.arm.grip_state.get("width_mm")
        self.arm.planner.set_world(obstacles, held, finger_y=(opening / 2000.0) if opening else 0.04)

    def set_speed(self, careful: bool):
        """'Slow & careful' halves joint and straight-line speeds."""
        self.careful = careful
        self.arm.max_speed = 0.5 if careful else 1.0
        self.arm.linear_speed = 0.04 if careful else 0.08

    def safe_height(self) -> float:
        """
        Height (tool0) to travel at so neither the gripper nor what it holds can
        hit anything: above the tallest object seen, plus the length of a held
        object hanging below the fingers, plus a margin.
        """
        tallest = max([d.height for d in self.detections.values()] + [0.12])
        hanging = self.held["grasp_z"] if self.held else 0.0
        return min(max(0.16, tallest + hanging + 0.05), 0.30)

    @staticmethod
    def _reach_height(x, y, z_wanted, z_min, yaw=0.0) -> float:
        """The highest z <= z_wanted (down to z_min) where the arm can reach (x, y) pointing down."""
        z = z_wanted
        while z > z_min:
            if solve_pose(x, y, z, 0.0, 0.0, yaw).success:
                return z
            z -= 0.01
        return max(z_min, z)

    def _travel(self, x, y, z_end, yaw=0.0) -> "object":
        """
        Go somewhere without sweeping through things: straight up to a safe
        height, straight across at that height, then (if z_end is lower)
        straight down. Falls back to a joint move if a straight line can't be followed.
        """
        safe = self.safe_height()
        cx, cy, cz = self.arm.tool_pose()[:3] if self.arm.q else (x, y, safe)
        # Far out, the arm can't reach as high while pointing down: travel as
        # high as both ends allow (the collision checks still guard the move).
        safe = min(self._reach_height(cx, cy, safe, cz, yaw), self._reach_height(x, y, safe, z_end, yaw))
        if cz < safe - 0.01:
            r = self.arm.move_pose(cx, cy, safe, yaw=self.arm.tool_pose()[5], straight=True)
            if not r.success:
                self.arm.move_pose(cx, cy, safe)
        if math.hypot(x - cx, y - cy) > 0.005:
            r = self.arm.move_pose(x, y, safe, yaw=yaw, straight=True)
            if not r.success:
                r = self.arm.move_pose(x, y, safe, yaw=yaw)
                if not r.success:
                    return r
        return self.arm.move_pose(x, y, z_end, yaw=yaw, straight=True)

    # ------------------------------------------------------------- memory
    @staticmethod
    def _load_memory() -> dict:
        try:
            with open(MEMORY_FILE) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def _save_memory(self):
        os.makedirs(os.path.dirname(MEMORY_FILE), exist_ok=True)
        with open(MEMORY_FILE, "w") as f:
            json.dump(self.memory, f, indent=1)

    def forget_memory(self):
        self.memory = {}
        try:
            os.remove(MEMORY_FILE)
        except FileNotFoundError:
            pass

    def _remember(self, label, tries, hold_force):
        """Store the lightest grip that held, and a rough weight from the slip test."""
        if not label:
            return
        failed = [t["force_n"] for t in tries if not t["held"]]
        held = [t["force_n"] for t in tries if t["held"]]
        label = memory_key(label)
        m = self.memory.get(label, {"picks": 0})
        m["picks"] = m.get("picks", 0) + 1
        m["hold_force_n"] = round(held[-1] if held else hold_force, 2)
        # friction can carry GRIP_FRICTION * 2F newtons: held at F -> weighs less than that;
        # slipped at F' -> weighs more. Halfway between is our guess.
        upper = 2 * GRIP_FRICTION * m["hold_force_n"] / 9.81 * 1000
        if failed:
            lower = 2 * GRIP_FRICTION * max(failed) / 9.81 * 1000
            m["weight_g"], m["weight_note"] = round((lower + upper) / 2, -1), "about"
        elif "weight_g" not in m or m.get("weight_note") == "under":
            m["weight_g"], m["weight_note"] = round(upper, -1), "under"
        m["updated"] = time.time()
        self.memory[label] = m
        self._save_memory()

    def latest_image(self) -> Optional[np.ndarray]:
        return self._rgb

    def mend_objects(self):
        """Simulator only: un-break everything and empty the tray (used by 'reset scene')."""
        self._reset_pub.publish(Empty())
        self.broken.clear()
        self.tray_used = [None] * len(TRAY_SPOTS)

    def cancel(self):
        self.arm.cancel()

    # ------------------------------------------------------------- skills
    def status(self) -> dict:
        g = self.arm.grip_state
        x, y, z, r, p, yw = self.arm.tool_pose() if self.arm.q else (None,) * 6
        return {
            "gripper_position_m": None if x is None else [round(x, 3), round(y, 3), round(z, 3)],
            "gripper_rpy_deg": None if x is None else [round(math.degrees(a)) for a in (r, p, yw)],
            "gripper": {
                "opening_mm": g.get("width_mm"),
                "flex_force_n": g.get("force_n"),
                "holding_something": g.get("holding", False),
                "target_force_n": g.get("target_force_n"),
            },
            "holding": self.held,
            "known_objects": [d.summary() for d in self.detections.values()],
            "seconds_since_last_look": round(time.monotonic() - self.last_look_time) if self.last_look_time else None,
            "broken_objects": list(self.broken),
        }

    def look(self) -> dict:
        """Move to the scan pose, take a fresh picture and detect objects."""
        with self.lock:
            self.arm.reset_cancel()
            res = self._travel(SCAN_POSE[0], SCAN_POSE[1], SCAN_POSE[2])
            if not res.success:
                return {"ok": False, "error": f"can't reach the scan pose: {res.message}"}
            shot = self._snapshot()
            if shot is None:
                return {"ok": False, "error": "no image from the wrist camera (is Gazebo running?)"}
            rgb, depth, K, q = shot
            dets = self._detect(rgb, depth, K, q)
            self.last_look_rgb = rgb
            self.last_look_q = q
            self.detections = {d.id: d for d in dets}
            self.last_look_time = time.monotonic()
            self.last_image_b64 = image_to_base64(annotate(rgb, dets))
            self.notify("looked", {"count": len(dets)})
            held = f"; the gripper is holding object #{self.held['id']}" if self.held else ""
            return {
                "ok": True,
                "objects": [d.summary() for d in dets],
                "note": ("Positions are metres from the robot base (x forward, y left), heights above the table. "
                         "width = size across the narrow side, what the fingers close on (max 74 mm)." + held),
                "image_b64": self.last_image_b64,
            }

    def _detect(self, rgb, depth, K, q):
        """
        Find objects, through the realism filter (noisy depth, the camera a
        little off where we think), then minus the camera correction found by
        calibrate_camera().
        """
        dets = detect_objects(rgb, self.realism.depth(depth), K, self.realism.camera_pose(camera_pose(q)))
        cx, cy = self.camera_correction
        for d in dets:
            d.x, d.y = d.x - cx, d.y - cy
        return dets

    def calibrate_camera(self, object_id: int, spot=None) -> dict:
        """
        Hand-eye calibration, the simple version: pick a block up by touch
        (the closing fingers centre it), put it down at a spot we know
        exactly, step back and look at it from the close-look height. Where
        the camera says it is minus where the hand put it = the camera's
        error, taken off every detection from now on.
        """
        self.camera_correction = (0.0, 0.0)
        res = self.pick(object_id)
        if not res.get("ok"):
            return {"ok": False, "error": f"couldn't pick up the block: {res.get('error')}"}
        spot = spot or self.last_pick_xy  # by default: right where it came from (clear now)
        res = self.place_on_table(*spot)
        if not res.get("ok"):
            return {"ok": False, "error": f"couldn't put it down: {res.get('error')}"}
        with self.lock:
            # centre it by touch: a pinch pushes it into the middle across the fingers; a second
            # pinch with the hand turned 90 degrees does the other direction. Now it's right
            # under the hand, wherever the camera thinks it is.
            z = 0.026
            for yaw in (0.0, math.pi / 2):
                self.arm.gripper_open(80)
                if not self._travel(spot[0], spot[1], z, yaw).success:
                    return {"ok": False, "error": "can't reach it to centre it"}
                self.arm.grip(2.0)
                self.arm.sleep(0.3)
                self.arm.gripper_open(80)
                self.arm.move_pose(spot[0], spot[1], 0.10, yaw=yaw, straight=True, touching=[spot])
            K = self._info
            look = self.camera_spot_above(spot[0], spot[1], K, (0.19, 0.23, 0.27)) if K is not None else None
            if look is None or not self._travel(*look).success:
                return {"ok": False, "error": "can't look at it from close up"}
            shot = self._snapshot()
            if shot is None:
                return {"ok": False, "error": "no picture from the camera"}
            near = [d for d in self._detect(*shot) if math.hypot(d.x - spot[0], d.y - spot[1]) < 0.05]
            if not near:
                return {"ok": False, "error": "I can't see the block where I put it"}
            d = min(near, key=lambda d: math.hypot(d.x - spot[0], d.y - spot[1]))
            self.camera_correction = (d.x - spot[0], d.y - spot[1])
            self.detections = {}
            mm = [round(v * 1000, 1) for v in self.camera_correction]
            self.notify("calibrated", {"mm": mm})
            return {"ok": True, "correction_mm": mm}

    def set_realism(self, level: str, coping: bool):
        if level != self.realism.level.name:
            self.camera_correction = (0.0, 0.0)  # a different camera error: calibrate again
        self.realism.set(level)
        self.coping = coping
        self.arm.joint_bias = list(self.realism.joint_bias)

    def _snapshot(self):
        """(rgb, depth, K, q): a fresh picture taken after the arm stopped, or None."""
        self.arm.sleep(0.4)  # let the arm settle
        asked = time.monotonic()
        while self._rgb_time < asked + 0.15:  # wait for a frame taken after we stopped
            if time.monotonic() - asked > 5.0:
                return None
            self.arm.sleep(0.05)
        return self._rgb.copy(), self._depth.copy(), self._info, list(self.arm.q)

    def camera_spot_above(self, x, y, K, heights=(SCAN_POSE[2], 0.29, 0.25)):
        """
        (tool x, y, z, yaw) that puts the middle of the camera picture on (x, y),
        or None if the arm can't get there. The camera sits 55 mm to one side of
        the gripper, so turning the wrist moves the view: turned round, the
        camera looks further out than the arm could reach facing forward.
        """
        for z in heights:
            for yaw in (0.0, 3.0, -3.0, 1.57, -1.57):
                # first guess: the picture's middle is ~55 mm behind the tool (turned with the wrist)
                tx, ty, q = x + 0.055 * math.cos(yaw), y + 0.055 * math.sin(yaw), self.arm.q
                for _ in range(4):  # move the tool until the picture's middle is on (x, y)
                    res = solve_pose(tx, ty, z, 0.0, 0.0, yaw, seed=q)
                    if not res.success:
                        break
                    q = res.joints
                    c = pixel_to_table(K[2], K[5], K, camera_pose(q))
                    if c is None:
                        break
                    if math.hypot(c[0] - x, c[1] - y) < 0.005:
                        return tx, ty, z, yaw
                    tx, ty = tx + x - c[0], ty + y - c[1]
        return None

    def _closer_look(self, d: Detection) -> Detection:
        """
        An object at the edge of the picture is cut off, so its size and centre
        are wrong (a round can looks like a narrower box). Look again with the
        camera right above it, and use that measurement instead.
        """
        K = self._info
        # with realism on, look from low down: the arm is then shaped almost as it
        # will be when gripping, so the joints' calibration errors move the camera
        # and the fingers alike, and cancel out
        heights = (0.19, 0.23, 0.27, SCAN_POSE[2]) if self.realism.active and self.coping else (SCAN_POSE[2], 0.29, 0.25)
        spot = self.camera_spot_above(d.x, d.y, K, heights) if K is not None else None
        if spot is None or not self._travel(*spot).success:
            return d
        shot = self._snapshot()
        if shot is None:
            return d
        rgb, depth, K, q = shot
        near = [n for n in self._detect(rgb, depth, K, q)
                if math.hypot(n.x - d.x, n.y - d.y) < 0.04 and not n.partial]
        if not near:
            return d
        best = min(near, key=lambda n: math.hypot(n.x - d.x, n.y - d.y))
        best.id = d.id
        self.detections[d.id] = best
        return best

    def pick(self, object_id: int, force_n: Optional[float] = None) -> dict:
        """Pick up a detected object, squeezing with force_n newtons per finger (None = grip by touch)."""
        d = self.detections.get(int(object_id))
        label = self.name_of(d.x, d.y, top=d.height) if d else None
        self._picking_label = label
        res = self._pick(object_id, force_n)
        d = self.detections.get(int(object_id), d)  # a closer look may have measured it again
        where = {"x": d.x, "y": d.y} if d else {}
        if res.get("ok") and self.held:
            self.held.update({"label": label, "from": (d.x, d.y), "width": d.width, "round": d.round,
                              "yaw": d.yaw})
            if res.get("tries"):
                self._remember(label, res["tries"], res["grip_force_n"] / 1.3)
        if res.get("ok"):
            self.last_pick_xy = (d.x, d.y)
            self.last_pick_info = res
            self.notify("picked", {**where, "label": label, "force_n": res["grip_force_n"],
                                   "slips": sum(1 for t in res.get("tries") or [] if not t["held"]), "width_mm": res.get("object_width_mm"),
                                   "flex_force_n": res.get("flex_force_n")})
        else:
            self.notify("pick_failed", {**where, "label": label, "reason": res.get("error", "")})
        return res

    def _pick(self, object_id: int, force_n: Optional[float]) -> dict:
        with self.lock:
            self.arm.reset_cancel()
            d = self.detections.get(int(object_id))
            self.last_grasp_true = None  # (set again below, once the fingers really close on it)
            if d is None:
                return {"ok": False, "error": f"no object #{object_id}; call look_at_table first"}
            if self.held:
                return {"ok": False, "error": f"already holding object #{self.held['id']}; place it first"}
            # cut off at the edge of the picture: measure it properly first. With
            # realism on, always: seen from right above, the camera (riding on the
            # hand) measures it relative to the fingers, so joint errors cancel out
            if d.partial or (self.realism.active and self.coping):
                d = self._closer_look(d)
            if d.width > MAX_GRIP_WIDTH:
                return {"ok": False, "error": f"it's {d.width * 1000:.0f} mm wide and the hand opens to 74 mm: "
                                              "push it instead (drag it in the 3D view)"}
            auto = force_n is None
            force_n = 1.5 if auto else min(max(float(force_n), 0.5), 20.0)
            x, y, z, yaw = grasp_plan(d)
            # hover above it before going down, but not higher than the arm can reach there
            travel = self._reach_height(x, y, max(d.height + 0.08, 0.14), d.height + 0.03, yaw)
            broken_before = set(self.broken)

            self.arm.gripper_open(80)
            res = self._travel(x, y, travel, yaw)  # safely to above the object
            if res.success:
                # straight down onto it; if the hand would hit a neighbour (the camera
                # sits on one side), turn the hand round and try again
                turned = False
                for yw in grip_yaws(d, yaw):
                    if not self._fingers_fit(d, x, y, z, yw):
                        continue  # a finger would land on a neighbour: try the hand another way round
                    if turned or abs(yw - yaw) > 1e-6:
                        self.arm.move_pose(x, y, travel, yaw=yw, straight=True)
                    turned = True
                    res = self.arm.move_pose(x, y, z, yaw=yw, straight=True)
                    if res.success:
                        yaw = yw
                        break
                if not turned:
                    self.arm.move_pose(x, y, travel, yaw=yaw, straight=True)
                    return {"ok": False, "error": "it's squeezed between other things: no room for my fingers on "
                                                  "either side (push its neighbour away first)"}
            if not res.success:
                self.arm.move_pose(x, y, travel, yaw=yaw, straight=True)
                return {"ok": False, "error": f"can't reach object #{d.id}: {res.message}"}
            # where the fingers REALLY are (true joints = believed + calibration error), for realism experiments
            tq = [a + b for a, b in zip(self.arm.q, self.arm.joint_bias)]
            self.last_grasp_true = [float(v) for v in forward_kinematics(tq)[:2, 3]]
            g = self.arm.grip(1.0 if auto else force_n)
            if not g.get("holding"):
                self.arm.gripper_open(80)
                self.arm.move_pose(x, y, travel, yaw=yaw, straight=True)
                why = "the fingers closed on nothing" if g.get("missed") else "the flex sensors felt no firm contact"
                return {"ok": False, "error": f"grasp failed: {why}. The object may have moved; look again.",
                        "sensors": {"flex_force_n": g.get("force_n"), "opening_mm": g.get("width_mm"),
                                    "mode": g.get("mode")}}
            measured = {"flex_force_n": g.get("force_n"), "object_width_mm": g.get("object_width_mm")}
            touch = {}
            if auto:
                touch, force_n = self._grip_by_touch(x, y, z, yaw)
                if force_n is None:
                    self.arm.gripper_open(80)
                    self.arm.move_pose(x, y, travel, yaw=yaw, straight=True)
                    return {"ok": False, "error": "it kept slipping even at 15 N; too heavy or too slippery", **touch}
            self.arm.move_pose(x, y, travel, yaw=yaw, straight=True)
            self.arm.sleep(0.3)
            g2 = self.arm.grip_state
            newly_broken = [b for b in self.broken if b not in broken_before]
            if not g2.get("holding"):
                return {"ok": False, "error": "lost the object while lifting (it slipped out)", **measured,
                        "broken": newly_broken}
            self.held = {"id": d.id, "height": d.height, "grasp_z": z, "force_n": force_n, "color": d.color}
            self.detections.pop(d.id, None)  # it's no longer on the table
            result = {"ok": True, "picked": d.id, "grip_force_n": round(force_n, 2), **measured,
                      "flex_force_after_lift_n": g2.get("force_n"), **touch}
            if newly_broken:
                result["warning"] = f"the simulator reports {', '.join(newly_broken)} BROKE while gripping (squeezed too hard)"
            return result

    def _grip_by_touch(self, x, y, z, yaw):
        """See _touch(); starts from the force that worked last time for this object, if any."""
        mem = self.memory.get(memory_key(getattr(self, "_picking_label", None) or ""))
        return self._touch(x, y, z, yaw, start=mem.get("hold_force_n", 1.5) if mem else 1.5)

    def _touch(self, x, y, z, yaw, start=1.5):
        """
        Find the lightest grip that holds, the way a careful hand does:
          1. lift a little with a light squeeze (1.5 N)
          2. if it slips (flex contact lost), put it down, squeeze 1.5x harder and
             try again (1.5, 2.25, 3.4 ... up to 15 N)
          3. carry it with a 30 % safety margin on top
        Fragile things stay safe because the grip never goes higher than needed.
        Returns (report, carry_force) - carry_force None if nothing held.
        """
        force, tries = start, []
        while force <= 15.0:
            self.arm.grip(force)
            self.arm.move_pose(x, y, z + 0.015, yaw=yaw, straight=True, seconds=0.8)
            self.arm.sleep(0.5)
            gs = self.arm.grip_state
            # In the simulator, gripper_sim reports exactly what is held (an object that
            # slipped down but still touches both pads isn't "held"); on real hardware
            # nothing publishes /gripper/grasped and the flex contact alone decides.
            in_sim = self.node.count_publishers("/gripper/grasped") > 0
            held = gs.get("holding") and (not in_sim or gs.get("grasped", "") != "")
            tries.append({"force_n": round(force, 2), "held": bool(held)})
            if held:
                carry = min(force * 1.3, 15.0)  # a margin for the bumps of carrying it
                self.arm.grip(carry)
                return {"grip": "by touch", "tries": tries}, carry
            # it slipped: back down, squeeze harder
            self.arm.move_pose(x, y, z, yaw=yaw, straight=True, seconds=0.8)
            self.arm.sleep(0.3)
            force *= 1.5
        return {"grip": "by touch", "tries": tries}, None

    def _release_at(self, x, y, surface_z, kind="table") -> dict:
        """Lower the held object onto a surface and let go, opening only a little wider than it."""
        held = self.held
        if not held:
            return {"ok": False, "error": "not holding anything"}
        travel = max(held["height"] + surface_z + 0.10, 0.16)
        release_z = surface_z + held["grasp_z"] + 0.012
        res = self._travel(x, y, release_z)
        if not res.success:
            return {"ok": False, "error": f"can't reach ({x:.2f}, {y:.2f}): {res.message}"}
        width = (self.arm.grip_state.get("width_mm") or 60.0) + 16.0  # don't knock its neighbours
        self.arm.gripper_open(min(80.0, max(30.0, width)))
        self.arm.sleep(0.4)
        self.arm.move_pose(x, y, travel, straight=True)
        self.arm.gripper_open(80, wait=False)
        self.held = None
        self.detections = {}  # the table changed: look again before the next pick
        self.moves.append({"label": held.get("label"), "from": held.get("from"), "to": (x, y), "kind": kind,
                           "surface_z": surface_z, "height": held["height"], "width": held.get("width", 0.04),
                           "round": held.get("round", True), "yaw": held.get("yaw", 0.0)})
        del self.moves[:-30]
        self.notify("placed", {"x": x, "y": y, "tray": kind == "tray", "kind": kind})
        return {"ok": True, "placed": held["id"], "at": [round(x, 3), round(y, 3)]}

    def place_in_tray(self) -> dict:
        with self.lock:
            self.arm.reset_cancel()
            if not self.held:
                return {"ok": False, "error": "not holding anything"}
            if None not in self.tray_used:
                return {"ok": False, "error": "the tray is full (4 things); put this one on the table instead"}
            res = {}
            for spot, used in enumerate(self.tray_used):  # the far corners can be out of reach for tall things
                if used is not None:
                    continue
                off = TRAY_SPOTS[spot]
                res = self._release_at(TRAY[0] + off[0], TRAY[1] + off[1], TRAY_FLOOR, kind="tray")
                if res.get("ok"):
                    self.tray_used[spot] = res["placed"]
                    return res
            return {"ok": False, "error": f"no free place in the tray I can reach with it ({res.get('error')})"}

    def tray_free(self) -> int:
        return self.tray_used.count(None)

    def place_on_table(self, x: float, y: float) -> dict:
        with self.lock:
            self.arm.reset_cancel()
            if abs(x - TRAY[0]) < 0.15 and abs(y - TRAY[1]) < 0.15:
                return {"ok": False, "error": "that's the tray; use place_in_tray"}
            return self._release_at(float(x), float(y), 0.0)

    def pick_at(self, x: float, y: float, force_n: Optional[float] = None) -> dict:
        """Look, find the object nearest (x, y) and pick it up (used by click-to-pick)."""
        seen = self.look()
        if not seen.get("ok"):
            return seen
        if not self.detections:
            return {"ok": False, "error": "the camera sees nothing on the table"}
        d = min(self.detections.values(), key=lambda o: math.hypot(o.x - x, o.y - y))
        if math.hypot(d.x - x, d.y - y) > 0.05:
            return {"ok": False, "error": "nothing there any more; it may have moved"}
        res = self.pick(d.id, force_n)
        if not res.get("ok") and "grasp failed" in res.get("error", ""):
            # one more try with a fresh look (the object may have been nudged)
            seen = self.look()
            if seen.get("ok") and self.detections:
                d = min(self.detections.values(), key=lambda o: math.hypot(o.x - x, o.y - y))
                if math.hypot(d.x - x, d.y - y) < 0.06:
                    res = self.pick(d.id, force_n)
                    res["retried"] = True
        return res

    @staticmethod
    def can_stack_on(base: Detection) -> bool:
        """Flat-topped things (boxes) or wide round ones (a can) can carry something."""
        return base.shape == "box" or base.width >= 0.06

    def place_on(self, base: Detection) -> dict:
        """Stack the held object on top of another detected object."""
        with self.lock:
            self.arm.reset_cancel()
            if not self.held:
                return {"ok": False, "error": "not holding anything"}
            if not self.can_stack_on(base):
                return {"ok": False, "error": "its top is round; nothing would stay on it"}
            careful, self.arm.linear_speed = self.arm.linear_speed, 0.03  # lower gently onto it
            try:
                return self._release_at(base.x, base.y, base.height, kind="stack")
            finally:
                self.arm.linear_speed = careful

    def undo(self) -> dict:
        """Put the last moved object back where it came from (it must still be where it was put)."""
        if not self.moves:
            return {"ok": False, "error": "nothing to undo"}
        m = self.moves[-1]
        if not m.get("from"):
            return {"ok": False, "error": "I don't know where that one came from"}
        if self.held:
            return {"ok": False, "error": "put down what I'm holding first"}
        if m["kind"] == "push":  # push it back the way it came
            self.detections[-1] = Detection(id=-1, x=m["to"][0], y=m["to"][1], height=m["height"],
                                            length=m.get("length", m["width"]), width=m["width"], yaw=m.get("yaw", 0.0),
                                            round=m.get("round", False), partial=False, color="", rgb=(0, 0, 0),
                                            bbox=(0, 0, 0, 0), pixels=0)
            undone = self.moves.pop()
            res = self.push(-1, *m["from"])
            if res.get("ok"):
                self.moves.pop()
                res["undone"] = undone
            return res
        # Pick it "blind" from where it was put: the tray is hidden from object finding.
        d = Detection(id=-1, x=m["to"][0], y=m["to"][1], height=m["surface_z"] + m["height"], length=m["width"],
                      width=m["width"], yaw=m["yaw"], round=m["round"], partial=False, color="", rgb=(0, 0, 0),
                      bbox=(0, 0, 0, 0), pixels=0)
        self.detections[-1] = d
        self._picking_label = m.get("label")
        res = self._pick(-1, None)
        self.detections.pop(-1, None)
        if not res.get("ok"):
            return {"ok": False, "error": f"couldn't pick it up again: {res.get('error')}"}
        self.held.update({"label": m.get("label"), "from": m["to"], "width": m["width"], "round": m["round"], "yaw": m["yaw"]})
        if m["kind"] == "tray":
            self.tray_used = [None if spot is not None and abs(TRAY[0] + TRAY_SPOTS[i][0] - m["to"][0]) < 0.01
                              and abs(TRAY[1] + TRAY_SPOTS[i][1] - m["to"][1]) < 0.01 else spot
                              for i, spot in enumerate(self.tray_used)]
        undone = self.moves.pop()
        res = self.place_on_table(*m["from"])
        if res.get("ok"):
            self.moves.pop()  # the undo move itself isn't something to undo
            res["undone"] = undone
        return res

    def push(self, object_id: int, x: float, y: float) -> dict:
        """
        Push a detected object so its centre ends up at (x, y): for things too
        wide to grip. The hand makes a fist, comes down behind the object
        (the camera, on one side of the hand, trailing), and pushes it along
        a straight line, slowly.
        """
        with self.lock:
            self.arm.reset_cancel()
            d = self.detections.get(int(object_id))
            if d is None:
                return {"ok": False, "error": f"no object #{object_id}; look first"}
            if self.held:
                return {"ok": False, "error": "put down what I'm holding first"}
            dx, dy = x - d.x, y - d.y
            dist = math.hypot(dx, dy)
            if dist < 0.01:
                return {"ok": True, "pushed_m": 0.0}
            if dist > 0.30:
                return {"ok": False, "error": "that's too far to push in one go (30 cm at most)"}
            ux, uy = dx / dist, dy / dist
            # how far the object reaches back towards the hand, along the push
            a = d.yaw
            reach = abs(d.length / 2 * (ux * math.cos(a) + uy * math.sin(a))) + \
                abs(d.width / 2 * (-ux * math.sin(a) + uy * math.cos(a)))
            back = reach + 0.035  # start this far behind the centre: room for the fingers
            sx, sy = d.x - ux * back, d.y - uy * back
            z = min(max(0.035, d.height * 0.5 + 0.02), 0.06)  # fingertips low on its side
            # Hand turn: the camera (on one side of the hand) trailing is best; turned
            # a quarter either way if that would bump a neighbour. Checked before moving.
            base = math.atan2(uy, ux)
            self._update_world()
            planner = self.arm.planner
            allow = planner.names_near([(d.x, d.y)], 0.03) if planner else set()
            yaw, hits = None, []
            for yw in (base, base + math.pi / 2, base - math.pi / 2):
                yw = (yw + math.pi) % (2 * math.pi) - math.pi
                ik = solve_pose(sx, sy, z, 0.0, 0.0, yw, seed=self.arm.q)
                hit = "out of reach" if not ik.success else (None if planner is None else planner.in_collision(
                    ik.joints, parts_vs_objects=("arm", "forearm", "gripper"), allow=allow))
                if hit is None:
                    yaw = yw
                    break
                hits.append(hit)
            if yaw is None:
                what = next((h for h in hits if h != "out of reach"), None)
                return {"ok": False, "error": "no room behind it for my hand" + (f": the {self.name_of_entity(what)} is in the way" if what else "")
                        + "; try pushing it another way"}
            self.arm.gripper_open(0)  # a fist
            res = self._travel(sx, sy, z, yaw)
            if not res.success:
                self.arm.gripper_open(80, wait=False)
                return {"ok": False, "error": f"can't get behind it: {res.message}"}
            speed = self.arm.linear_speed
            self.arm.linear_speed = 0.03  # slowly, so it slides instead of jumping
            try:
                # the closed fingers are ~1 cm thick, so they touch it after 2.5 cm:
                # travel that much further for the object itself to move `dist`
                travel = dist + (back - reach) - 0.01 + 0.006  # + the few mm it gives / slides back
                ex, ey = sx + ux * travel, sy + uy * travel
                res = self.arm.move_pose(ex, ey, z, yaw=yaw, straight=True, touching=[(d.x, d.y), (x, y)])
                if not res.success:
                    return {"ok": False, "error": f"can't push it there: {res.message}"}
                self.arm.move_pose(ex - ux * 0.02, ey - uy * 0.02, z, yaw=yaw, straight=True, touching=[(x, y)])
            finally:
                self.arm.linear_speed = speed
                cx, cy, cz = self.arm.tool_pose()[:3]
                self.arm.move_pose(cx, cy, max(cz, self.safe_height()), yaw=yaw, straight=True, touching=[(x, y)])
                self.arm.gripper_open(80, wait=False)
            self.detections = {}  # it moved: look again before the next thing
            self.moves.append({"label": self.name_of(d.x, d.y, top=d.height), "from": (d.x, d.y), "to": (x, y),
                               "kind": "push", "surface_z": 0.0, "height": d.height, "width": d.width,
                               "length": d.length, "yaw": d.yaw, "round": d.round})
            self.notify("pushed", {"label": self.name_of(d.x, d.y, top=d.height), "cm": round(dist * 100)})
            return {"ok": True, "pushed_m": round(dist, 3)}

    def draw(self, strokes, pad, speed: float = 0.04) -> dict:
        """
        Draw strokes (lists of (u, v) in metres: u to the right, v up, for a
        person standing in front of the table facing the robot) on the pad
        at pad = (x, y, yaw, top_z), with the marker the hand is holding.
        The tip hangs `grasp_z` below tool0 (it stood on the table when
        picked up), so the hand keeps tool0 that far above the paper.
        """
        with self.lock:
            self.arm.reset_cancel()
            if not self.held or "marker" not in (self.held.get("label") or "") and "pen" not in (self.held.get("label") or ""):
                return {"ok": False, "error": "I need to be holding the marker pen"}
            px, py, pyaw, top = pad
            c, sn = math.cos(pyaw), math.sin(pyaw)

            def world(u, v):  # right = +y, up = -x (turned with the pad)
                return px + (-v) * c - u * sn, py + (-v) * sn + u * c

            hang = self.held["grasp_z"]
            z_down = top + hang + 0.0008  # tip just touching the paper
            z_up = z_down + 0.015
            allow = ("table",)
            self.drawing = True
            try:
                for k, stroke in enumerate(strokes):
                    pts = [world(u, v) for u, v in stroke]
                    x0, y0 = pts[0]
                    if k == 0:
                        res = self._travel(x0, y0, z_up)
                    else:
                        res = self.arm.move_pose(x0, y0, z_up, straight=True, allow=allow)
                    if res.success:
                        res = self.arm.move_pose(x0, y0, z_down, straight=True, allow=allow, seconds=0.5)
                    if res.success and len(pts) > 1:
                        res = self.arm.move_path([(x, y, z_down) for x, y in pts[1:]], speed=speed, allow=allow)
                    self.arm.move_pose(*self.arm.tool_pose()[:2], z_up, straight=True, allow=allow, seconds=0.5)
                    if not res.success:
                        return {"ok": False, "error": f"can't draw there: {res.message}"}
            finally:
                self.drawing = False
            cx, cy = self.arm.tool_pose()[:2]
            self.arm.move_pose(cx, cy, max(self.safe_height(), z_up), straight=True, allow=allow)
            self.notify("drew", {"strokes": len(strokes)})
            return {"ok": True, "strokes": len(strokes)}

    def learned_push(self, object_id: int, x: float, y: float, block_xy, max_steps: int = 160, brain: str = "ppo") -> dict:
        """
        Push with the brain trained in the practice world (learning/train.py):
        about 10 times a second it gets the same 6 numbers it practised with
        (block - hand, goal - block, hand speed) and says which way to move the
        closed hand. block_xy() -> where the block really is now (the
        simulator's exact positions here; a real robot would use its camera).
        brain: "ppo" (reinforcement learning, randomized practice), "evolution"
        or "evolution_random" (learning/train.py, without / with randomization).
        """
        from arm_control.learning.train import BRAINS, load, policy
        from arm_control.learning import push_env as E

        with self.lock:
            self.arm.reset_cancel()
            d = self.detections.get(int(object_id))
            if d is None:
                return {"ok": False, "error": f"no object #{object_id}; look first"}
            if self.held:
                return {"ok": False, "error": "put down what I'm holding first"}
            if brain not in BRAINS:
                return {"ok": False, "error": f"no brain called {brain!r}; try one of {', '.join(BRAINS)}"}
            brain = policy(load(BRAINS[brain]))
            bx, by = block_xy()
            ux, uy = x - bx, y - by
            dist0 = math.hypot(ux, uy)
            if dist0 < 0.015:
                return {"ok": True, "steps": 0, "final_mm": dist0 * 1000}
            ux, uy = ux / dist0, uy / dist0
            yaw = math.atan2(uy, ux)  # the camera, on one side of the hand, trails behind
            z = min(max(0.035, d.height * 0.5 + 0.02), 0.06)
            self.arm.gripper_open(0)  # a fist
            start = (bx - ux * 0.07, by - uy * 0.07)
            res = self._travel(*start, z, yaw)
            if not res.success:
                self.arm.gripper_open(80, wait=False)
                return {"ok": False, "error": f"can't get behind it: {res.message}"}
            hv = np.zeros(2)
            steps = 0
            try:
                for steps in range(1, max_steps + 1):
                    bx, by = block_xy()
                    hx, hy = self.arm.tool_pose()[:2]
                    if math.hypot(x - bx, y - by) < 0.015:
                        break
                    obs = [(bx - hx) * 10, (by - hy) * 10, (x - bx) * 10, (y - by) * 10, hv[0] / E.MAX_SPEED, hv[1] / E.MAX_SPEED]
                    hv = np.asarray(brain(obs)) * E.MAX_SPEED
                    tx = min(max(hx + hv[0] * E.DT, E.AREA_X[0]), E.AREA_X[1])
                    ty = min(max(hy + hv[1] * E.DT, E.AREA_Y[0]), E.AREA_Y[1])
                    r = self.arm.move_pose(tx, ty, z, yaw=yaw, straight=True, seconds=E.DT, touching=[(bx, by), (x, y)])
                    if not r.success:
                        return {"ok": False, "error": f"the brain wanted a move I can't make: {r.message}", "steps": steps}
            finally:
                cx, cy = self.arm.tool_pose()[:2]
                self.arm.move_pose(cx, cy, max(z + 0.08, 0.14), yaw=yaw, straight=True, touching=[(x, y)])
                self.arm.gripper_open(80, wait=False)
            bx, by = block_xy()
            final = math.hypot(x - bx, y - by)
            self.detections = {}
            self.notify("pushed", {"label": self.name_of(d.x, d.y, top=d.height), "cm": round(dist0 * 100)})
            return {"ok": final < 0.015, "steps": steps, "final_mm": round(final * 1000, 1),
                    "error": None if final < 0.015 else f"the block ended {final * 1000:.0f} mm from the goal"}

    def pour(self, x: float = TRAY[0], y: float = TRAY[1], hold_s: float = 2.0) -> dict:
        """
        Pour the held object out over (x, y), the tray by default: carry it
        there upright, tip it forward round the line between the finger pads
        (the natural hinge of a grip), hold it, and stand it up again.
        """
        with self.lock:
            self.arm.reset_cancel()
            if not self.held:
                return {"ok": False, "error": "not holding anything to pour"}
            # high enough that the object, swinging round the fingers, clears everything
            z = max(0.22, self.safe_height())
            res = self._travel(x, y, z)
            if not res.success:
                return {"ok": False, "error": f"can't get above ({x:.2f}, {y:.2f}): {res.message}"}
            for tilt in (115, 100, 90, 75):  # as far as the arm can turn its wrist there
                if solve_pose(x, y, z, 0.0, math.radians(tilt), 0.0, seed=self.arm.q).success:
                    break
            else:
                return {"ok": False, "error": "can't tip the hand over there"}
            hang = self.held["height"] - self.held["grasp_z"]  # the open top is above the fingers
            self.pouring = {"label": self.held.get("label"), "x": x, "y": y, "top": hang}
            self.notify("pouring", {"label": self.held.get("label")})
            try:
                self.arm.move_pose(x, y, z, 0.0, math.radians(tilt), 0.0, straight=True, seconds=2.5)
                self.arm.sleep(hold_s)
                self.arm.move_pose(x, y, z, 0.0, 0.0, 0.0, straight=True, seconds=2.0)
            finally:
                self.pouring = None
            return {"ok": True, "tilt_deg": tilt}

    def handover(self, timeout: float = 30.0) -> dict:
        """
        Hold the object out and let go when someone takes it. A pull is felt
        as the object slipping out (simulator), or as a jump in the flex
        forces (real sensors). Nobody within `timeout` s: put it back.
        """
        with self.lock:
            self.arm.reset_cancel()
            if not self.held:
                return {"ok": False, "error": "not holding anything"}
            res = self._travel(*HANDOVER_POSE)
            if not res.success:
                return {"ok": False, "error": f"can't reach the hand-over spot: {res.message}"}
            self.arm.sleep(0.5)
            in_sim = self.node.count_publishers("/gripper/grasped") > 0
            f0 = sum(self.arm.grip_state.get("force_n") or [0, 0])
            label = self.held.get("label")
            self.handover_waiting = True
            self.notify("handover", {"label": label})
            try:
                end, pulled = time.monotonic() + timeout, 0
                while time.monotonic() < end:
                    self.arm.sleep(0.05)
                    gs = self.arm.grip_state
                    if in_sim:
                        taken = gs.get("grasped", "x") == ""
                    else:
                        pulled = pulled + 1 if abs(sum(gs.get("force_n") or [0, 0]) - f0) > 1.5 else 0
                        taken = pulled >= 3  # ~0.15 s of a clear pull
                    if taken:
                        self.arm.gripper_open(80)
                        self.held = None
                        self.detections = {}
                        self.notify("handed_over", {"label": label})
                        return {"ok": True, "handed_over": label or "it"}
            finally:
                self.handover_waiting = False
        # nobody took it
        back = self.put_back()
        return {"ok": False, "error": "nobody took it, so I put it back" + ("" if back.get("ok") else f" (and that failed: {back.get('error')})")}

    def put_back(self) -> dict:
        """Put the held object back where it was picked up."""
        if not self.held or not self.last_pick_xy:
            return {"ok": False, "error": "not holding anything"}
        return self.place_on_table(*self.last_pick_xy)

    def move_to(self, x, y, z, roll=0.0, pitch=0.0, yaw=0.0) -> dict:
        with self.lock:
            self.arm.reset_cancel()
            if z < 0.02:
                return {"ok": False, "error": "too close to the table (z must be at least 0.02 m)"}
            res = self.arm.move_pose(x, y, z, *(math.radians(a) for a in (roll, pitch, yaw)))
            return {"ok": res.success, "message": res.message}

    def open_gripper(self, width_mm: float = 80.0) -> dict:
        with self.lock:
            self.arm.reset_cancel()
            self.arm.gripper_open(width_mm)
            if self.held:
                self.held = None
                self.detections = {}
            return {"ok": True, "opening_mm": self.arm.grip_state.get("width_mm")}

    def grip(self, force_n: float) -> dict:
        with self.lock:
            self.arm.reset_cancel()
            g = self.arm.grip(min(max(float(force_n), 0.5), 20.0))
            return {"ok": bool(g.get("holding")), "flex_force_n": g.get("force_n"),
                    "object_width_mm": g.get("object_width_mm"), "missed": g.get("missed")}

    def home(self) -> dict:
        with self.lock:
            self.arm.reset_cancel()
            if not self.arm.move_joints(home_joints()):
                return {"ok": False, "error": f"can't go home: {self.arm.last_error}"}
            return {"ok": True}


__all__ = ["RobotSkills", "Cancelled"]
