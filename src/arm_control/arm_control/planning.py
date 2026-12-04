"""
Collision checking and path planning for the arm.

The arm is modelled as a chain of capsules (a line segment with a radius,
like a sausage) that follow the joints: upper arm, forearm, wrist drums,
gripper, fingers, camera, and whatever the gripper holds. The world is the
table top (a plane), the tray, and the objects on the table (boxes).

    planner = Planner()
    planner.set_world([Obstacle("egg", (0.42, -0.04), 0.021, 0.021, 0.055)])
    planner.in_collision(q)            -> name of what it would hit, or None
    path = planner.plan(q_start, q_goal)  -> list of joint configurations, or None

plan() first tries the direct joint-space move. Only if that would hit
something does it search for a way round with RRT-Connect: grow a random
tree of collision-free poses from each end until they meet, then shorten
the result. Units: metres, radians. Positions in base_link.
"""

import math
import random
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from arm_control.kinematics import FLANGE, LIMITS, joint_frames

# Tray (see arm_description/scripts/make_meshes.py): 24 cm square, 3.5 cm walls
TRAY_MIN = (-0.045, 0.235, 0.0)
TRAY_MAX = (0.205, 0.485, 0.035)
# The robot's own base column: only the forearm and beyond can hit it
BASE_MIN = (-0.075, -0.075, 0.0)
BASE_MAX = (0.075, 0.075, 0.20)


@dataclass
class Obstacle:
    """A box standing on the table, turned by yaw (objects are boxes or upright cylinders: both fit)."""
    name: str
    xy: Tuple[float, float]
    half_x: float
    half_y: float
    height: float
    z0: float = 0.0  # bottom (above the table top)
    yaw: float = 0.0  # turn about the vertical (radians): half_x is along this direction

    def bounds(self):
        """Corners in the box's own frame (centred on xy, turned by yaw)."""
        return ((-self.half_x, -self.half_y, self.z0), (self.half_x, self.half_y, self.z0 + self.height))


# Capsules: (from, to, radius, part). "from"/"to" are (frame index, offset in that frame);
# frames come from kinematics.joint_frames(): 0..5 = link1..link6, 6 = tool0.
_G = 6  # tool0
CAPSULES = [
    ((1, (0, -0.06, 0)), (1, (0, 0.06, 0)), 0.064, "arm"),          # shoulder drum
    ((1, (0, 0, 0.06)), (2, (0, 0, -0.05)), 0.045, "arm"),          # upper arm
    ((2, (0, -0.05, 0)), (2, (0, 0.05, 0)), 0.057, "arm"),          # elbow drum
    ((2, (0, 0, 0.05)), (3, (0, 0, -0.04)), 0.039, "forearm"),      # forearm
    ((3, (0, -0.045, 0)), (3, (0, 0.045, 0)), 0.048, "forearm"),    # wrist 1 drum
    ((4, (-0.045, 0, 0)), (4, (0.045, 0, 0)), 0.047, "forearm"),    # wrist 2 drum
    # gripper body: a 64 x 116 x 52 mm box below the mount (see arm.urdf.xacro)
    ((5, (0, -0.028, FLANGE + 0.024)), (5, (0, 0.028, FLANGE + 0.024)), 0.028, "gripper"),
    # wrist camera: 18 x 52 x 22 mm, 55 mm out front
    ((5, (0.055, -0.02, FLANGE + 0.022)), (5, (0.055, 0.02, FLANGE + 0.022)), 0.012, "gripper"),
]
# Finger pads: from the carriage (52 mm below the mount) to 100 mm below it
# (the tips are 25 mm below tool0); their sideways position follows the opening.
FINGER_TOP, FINGER_TIP, FINGER_R = FLANGE + 0.058, FLANGE + 0.100, 0.008
STEP = 0.02  # sample spacing along each capsule (m)


def _build_samples():
    """Points along every capsule, as (frame, local offset, radius, part) arrays."""
    frames, offsets, radii, parts = [], [], [], []
    for (fa, oa), (fb, ob), r, part in CAPSULES:
        n = 1  # a few points; the radius covers the gaps between them
        # length is only known for same-frame capsules; others are short: 3 points
        if fa == fb:
            n = max(1, int(np.linalg.norm(np.subtract(ob, oa)) / STEP))
        else:
            n = 4
        for k in range(n + 1):
            frames.append((fa, fb, k / n))
            offsets.append((oa, ob))
            radii.append(r)
            parts.append(part)
    return frames, offsets, np.array(radii), parts


_SAMPLES = _build_samples()


class Planner:
    def __init__(self, margin: float = 0.012, table_margin: float = 0.002):
        self.margin = margin  # keep this much clear of objects (m)
        self.table_margin = table_margin
        self.obstacles: List[Obstacle] = []
        self.held: Optional[Tuple[float, float]] = None  # (hanging length, radius) of the held object
        self.finger_y = 0.04  # each finger's distance from the middle (0.04 = fully open)
        self.ignore: Tuple[str, ...] = ()
        self._boxes = np.zeros((0, 2, 3))
        self._names: List[str] = []

    # ------------------------------------------------------------ world
    def set_world(self, obstacles: Sequence[Obstacle], held: Optional[Tuple[float, float]] = None,
                  finger_y: float = 0.04):
        """Objects on the table (not the one being held), what's in the gripper, how open it is."""
        self.obstacles = list(obstacles)
        self.held = held
        self.finger_y = finger_y
        self._rebuild()

    def _rebuild(self):
        tc = ((TRAY_MIN[0] + TRAY_MAX[0]) / 2, (TRAY_MIN[1] + TRAY_MAX[1]) / 2)
        tray = Obstacle("tray", tc, (TRAY_MAX[0] - TRAY_MIN[0]) / 2, (TRAY_MAX[1] - TRAY_MIN[1]) / 2, TRAY_MAX[2])
        obs = [tray] + [o for o in self.obstacles if o.name not in self.ignore]
        self._boxes = np.array([o.bounds() for o in obs], dtype=float).reshape(-1, 2, 3)
        self._frames = [(o.xy[0], o.xy[1], math.cos(o.yaw), math.sin(o.yaw)) for o in obs]
        self._names = [o.name for o in obs]

    # ------------------------------------------------------------ model
    def points(self, q: Sequence[float]):
        """Sample points on the arm for configuration q: (N x 3 positions, N radii, parts)."""
        F = joint_frames(q)
        (fr, off, radii, parts) = _SAMPLES
        P = np.empty((len(fr), 3))
        for i, ((fa, fb, a), (oa, ob)) in enumerate(zip(fr, off)):
            pa = F[fa][:3, :3] @ oa + F[fa][:3, 3]
            pb = F[fb][:3, :3] @ ob + F[fb][:3, 3]
            P[i] = pa + a * (pb - pa)
        R6 = F[5][:3, :3]
        fingers = []
        for side in (-1, 1):
            y = side * (self.finger_y + 0.0065)
            for z in np.linspace(FINGER_TOP, FINGER_TIP, 4):
                fingers.append(R6 @ (0.0, y, z) + F[5][:3, 3])
        P = np.vstack([P, fingers])
        radii = np.concatenate([radii, np.full(len(fingers), FINGER_R)])
        parts = list(parts) + ["fingers"] * len(fingers)
        if self.held:
            hang, r = self.held
            tool = F[_G]
            down = tool[:3, 2]  # tool Z points out of the fingers
            n = max(2, int(hang / (STEP / 2)))
            depths = [hang * k / n for k in range(n + 1)]
            extra = np.array([tool[:3, 3] + down * d for d in depths])
            P = np.vstack([P, extra])
            # full width higher up; near the bottom the spheres shrink so none
            # pokes out below the object's real bottom
            radii = np.concatenate([radii, [max(0.003, min(r, hang - d)) for d in depths]])
            parts = list(parts) + ["held"] * (n + 1)
        return P, radii, parts

    def in_collision(self, q: Sequence[float], parts_vs_objects=("arm", "forearm", "gripper", "fingers", "held"),
                     allow=(), margin: Optional[float] = None) -> Optional[str]:
        """
        What configuration q would hit ('table', 'tray', an object's name,
        'base', 'joint limits'), or None. Things named in `allow` don't count.
        """
        for v, (lo, hi) in zip(q, LIMITS):
            if v < lo or v > hi:
                return "joint limits"
        P, R, parts = self.points(q)
        if "table" not in allow and np.any(P[:, 2] - R < self.table_margin):
            return "table"
        parts = np.array(parts)
        # the arm's own base: only things far along the chain can reach it
        far = np.isin(parts, ("gripper", "fingers", "held"))
        if far.any() and "base" not in allow:
            d = _box_distance(P[far], np.array([BASE_MIN, BASE_MAX]))
            if np.any(d < R[far]):
                return "base"
        sel = np.isin(parts, parts_vs_objects)
        if len(self._boxes) and sel.any():
            Ps, Rs = P[sel], R[sel]
            for b, (cx, cy, c, s), name in zip(self._boxes, self._frames, self._names):
                if name in allow:
                    continue
                dx, dy = Ps[:, 0] - cx, Ps[:, 1] - cy  # into the box's own frame
                local = np.stack([c * dx + s * dy, -s * dx + c * dy, Ps[:, 2]], axis=1)
                if np.any(_box_distance(local, b) < Rs + (self.margin if margin is None else margin)):
                    return name
        return None

    def body_in_collision(self, q: Sequence[float]) -> Optional[str]:
        """
        For teleop, where you steer the gripper right up to things to pick
        them up: the fingers may go round objects, and the rest of the hand
        may come within 3 mm of them (instead of the usual 12 mm).
        """
        return self.in_collision(q, parts_vs_objects=("arm", "forearm", "gripper"), margin=0.003)

    def names_near(self, points, radius: float = 0.045):
        """Objects standing within `radius` (m, sideways) of any of the (x, y) points."""
        return {o.name for o in self.obstacles
                if any(math.hypot(o.xy[0] - x, o.xy[1] - y) < radius for x, y in points)}

    def straight_line_blocked(self, path, ends, extra_allow=()) -> Optional[str]:
        """
        For straight-line moves (down onto / up from things): the arm and the
        gripper body must stay clear of everything except the object at
        either end of the line (the one being picked or put down on).
        """
        allow = self.names_near(ends) | set(extra_allow)
        for q in path:
            hit = self.in_collision(q, parts_vs_objects=("arm", "forearm", "gripper"), allow=allow)
            if hit and hit != "joint limits":
                return hit
        return None

    def segment_free(self, qa, qb, resolution: float = 0.04, allow=()) -> Optional[str]:
        """None if the straight joint-space move qa -> qb is clear, else what it hits first."""
        qa, qb = np.asarray(qa, float), np.asarray(qb, float)
        n = max(1, int(np.max(np.abs(qb - qa)) / resolution))
        for k in range(1, n + 1):
            hit = self.in_collision(qa + (qb - qa) * k / n, allow=allow)
            if hit:
                return hit
        return None

    # ---------------------------------------------------------- planning
    def plan(self, q_start, q_goal, time_budget: float = 2.0, seed: Optional[int] = None) -> Optional[List[List[float]]]:
        """
        Collision-free path from q_start to q_goal (list of configurations,
        both ends included), or None. The start may be touching something
        (e.g. just after a grasp): it's allowed to move away from it.
        """
        q_start, q_goal = np.asarray(q_start, float), np.asarray(q_goal, float)
        # Already touching something (e.g. fingers still round a block just put
        # down)? Then moving on from it is allowed: it doesn't count this time.
        allow = set()
        for _ in range(4):
            hit = self.in_collision(q_start, allow=allow)
            if not hit or hit == "joint limits":
                break
            allow.add(hit)
        self.allowed = allow
        self.last_hit = self.in_collision(q_goal, allow=allow)
        if self.last_hit:
            return None
        if self.segment_free(q_start, q_goal, allow=allow) is None:
            return [q_start.tolist(), q_goal.tolist()]
        rng = random.Random(seed)
        lo = np.array([l for l, _ in LIMITS])
        hi = np.array([h for _, h in LIMITS])
        trees = [[q_start], [q_goal]]
        parents = [[-1], [-1]]
        step = 0.25
        end = time.monotonic() + time_budget

        def nearest(tree, q):
            d = np.linalg.norm(np.asarray(tree) - q, axis=1)
            return int(np.argmin(d))

        def extend(t, q_target):
            """Grow tree t one step towards q_target; returns the new node index or None."""
            tree = trees[t]
            i = nearest(tree, q_target)
            q_near = tree[i]
            diff = q_target - q_near
            dist = np.linalg.norm(diff)
            q_new = q_target if dist <= step else q_near + diff / dist * step
            if self.segment_free(q_near, q_new, allow=allow) is not None:
                return None
            tree.append(q_new)
            parents[t].append(i)
            return len(tree) - 1

        a = 0
        while time.monotonic() < end:
            q_rand = np.array([rng.uniform(l, h) for l, h in zip(lo, hi)])
            if rng.random() < 0.1:
                q_rand = trees[1 - a][0]
            new = extend(a, q_rand)
            if new is not None:
                # connect: grow the other tree towards the new node until blocked or joined
                target = trees[a][new]
                b = 1 - a
                while True:
                    got = extend(b, target)
                    if got is None:
                        break
                    if np.linalg.norm(trees[b][got] - target) < 1e-9:
                        path = self._join(trees, parents, a, new, b, got)
                        return self.shortcut(path, rng, allow=allow)
            a = 1 - a
        self.last_hit = "no way round found"
        return None

    @staticmethod
    def _join(trees, parents, a, ia, b, ib):
        def walk(t, i):
            out = []
            while i != -1:
                out.append(trees[t][i])
                i = parents[t][i]
            return out
        pa, pb = walk(a, ia), walk(b, ib)
        path = pa[::-1] + pb[1:] if a == 0 else pb[::-1] + pa[1:]
        return [np.asarray(q, float) for q in path]

    def shortcut(self, path, rng=None, tries: int = 60, allow=()):
        """Make a path shorter by skipping waypoints wherever the direct move is clear."""
        rng = rng or random.Random()
        path = list(path)
        for _ in range(tries):
            if len(path) <= 2:
                break
            i = rng.randrange(0, len(path) - 2)
            j = rng.randrange(i + 2, len(path))
            if self.segment_free(path[i], path[j], allow=allow) is None:
                path = path[:i + 1] + path[j:]
        return [np.asarray(q).tolist() for q in path]


def _box_distance(P: np.ndarray, box: np.ndarray) -> np.ndarray:
    """Distance from each point in P (N x 3) to an axis-aligned box [[min], [max]] (0 inside)."""
    d = np.maximum(np.maximum(box[0] - P, 0.0), P - box[1])
    return np.linalg.norm(d, axis=1)


def path_length(path) -> float:
    return float(sum(np.max(np.abs(np.subtract(b, a))) for a, b in zip(path, path[1:])))


def obstacles_from_scene(objects, sizes) -> List[Obstacle]:
    """
    Obstacles from Yoru Arm's object list ({name, x, y, z}) and scene sizes
    ({name: {shape, size}}). z is the object's centre above the table.
    """
    out = []
    for o in objects:
        spec = sizes.get(o["name"])
        if not spec:
            continue
        yaw = 0.0
        if spec["shape"] == "box":
            hx, hy, h = spec["size"][0] / 2, spec["size"][1] / 2, spec["size"][2]
            if o.get("q"):  # turned like the real thing
                qx, qy, qz, qw = o["q"]
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        else:
            hx = hy = spec["size"][0]
            h = spec["size"][1]
        out.append(Obstacle(o["name"], (o["x"], o["y"]), hx, hy, h, z0=max(0.0, o["z"] - h / 2), yaw=yaw))
    return out
