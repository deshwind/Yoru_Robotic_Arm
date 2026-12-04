"""
Things that can go on the table, and how to build them for Gazebo.

Used in two places:
  arm_bringup/scripts/make_world.py   writes the starting world (DEFAULT_SCENE)
  web_control (scene editor)          adds / removes objects while it runs

Each kind has a size, mass, colour and surface (friction, softness).
break_force: squeeze harder than this (newtons, any finger) and it "breaks"
(see arm_gazebo/src/fragile.cpp). None = unbreakable.
Positions are in base_link (the table top under the robot), metres.
"""

import math
import random
from typing import Dict, List, Optional, Sequence, Tuple

TABLE_H = 0.75  # world z of the table top
MESH = "model://arm_description/meshes"  # found via arm_description's gazebo_model_path export

WOOD = {"mu": 1.2, "kp": 1e6, "kd": 100}
HARD = {"mu": 1.0, "kp": 1e6, "kd": 100}


def _block(colour_name, rgb):
    return dict(label=f"{colour_name} wooden block", shape="box", size=[0.04, 0.04, 0.04],
                mass=0.05, color=rgb, surface=WOOD)


KINDS: Dict[str, dict] = {
    "red_block": _block("red", [0.85, 0.15, 0.12]),
    "green_block": _block("green", [0.20, 0.70, 0.25]),
    "blue_block": _block("blue", [0.15, 0.35, 0.85]),
    "yellow_block": _block("yellow", [0.95, 0.80, 0.15]),
    "purple_block": _block("purple", [0.55, 0.30, 0.80]),
    "glass": dict(label="drinking glass", shape="cylinder", size=[0.028, 0.09], mass=0.12,
                  color=[0.82, 0.92, 0.98], alpha=0.45, mesh="glass", break_force=6.0,
                  surface={"mu": 0.9, "kp": 1e6, "kd": 100}),
    "egg": dict(label="egg", shape="cylinder", size=[0.0205, 0.055], mass=0.06,
                color=[0.96, 0.91, 0.80], mesh="egg", break_force=3.5, surface=HARD),
    "sponge": dict(label="kitchen sponge", shape="box", size=[0.07, 0.045, 0.035], mass=0.02,
                   color=[0.98, 0.85, 0.20],
                   surface={"mu": 1.5, "kp": 5000, "kd": 50}),  # soft: squeezes ~2 mm at 10 N
    "can": dict(label="soda can", shape="cylinder", size=[0.033, 0.115], mass=0.35,
                color=[0.80, 0.12, 0.12], mesh="can", break_force=18.0, surface=HARD),
    "tea_box": dict(label="tea box", shape="box", size=[0.06, 0.05, 0.05], mass=0.09,
                    color=[0.25, 0.55, 0.55], surface={"mu": 0.8, "kp": 2e5, "kd": 80}),
    "lunch_box": dict(label="lunch box", shape="box", size=[0.13, 0.10, 0.05], mass=0.15,
                      color=[0.95, 0.55, 0.15], surface={"mu": 0.5, "kp": 2e5, "kd": 80}),  # too wide to grip: push it
    "marker": dict(label="marker pen", shape="cylinder", size=[0.011, 0.10], mass=0.02,
                   color=[0.12, 0.16, 0.35], surface={"mu": 1.2, "kp": 1e6, "kd": 100}),  # stands on its cap
    "drawing_pad": dict(label="drawing pad", shape="box", size=[0.15, 0.20, 0.003], mass=0.2,
                        color=[0.97, 0.97, 0.95], surface={"mu": 1.0, "kp": 1e6, "kd": 100},
                        static=True, flat=True),  # paper: fixed in place, too thin to grip or bump
    "paper_sheet": dict(label="sheet of paper", shape="box", size=[0.21, 0.297, 0.001], mass=0.01,
                        color=[0.98, 0.98, 0.98], surface={"mu": 1.0, "kp": 1e6, "kd": 100}, static=True, flat=True),
    "spool": dict(label="cotton spool", shape="cylinder", size=[0.022, 0.05], mass=0.04,
                  color=[0.90, 0.45, 0.60], surface=WOOD),
}

# The starting table: (kind, x, y, yaw). The model name is the kind.
DEFAULT_SCENE: List[Tuple[str, float, float, float]] = [
    ("red_block", 0.30, -0.24, 0.0),
    ("green_block", 0.42, -0.20, 0.35),
    ("blue_block", 0.30, 0.20, -0.2),
    ("glass", 0.30, -0.09, 0.0),
    ("egg", 0.42, -0.04, 0.0),
    ("sponge", 0.30, 0.06, 0.0),
    ("can", 0.42, 0.10, 0.0),
]

# Where new or shuffled objects may go: in easy reach and in the camera's view
# from the look pose (x 0.06..0.50, y -0.29..0.29), clear of the tray
# (y > 0.235) and of the colour zones at the front (x < 0.24)
FREE_X, FREE_Y = (0.25, 0.47), (-0.26, 0.20)
GAP = 0.03  # space kept between objects: room for a finger on each side


def add_desk_kind(n: int, shape: str, length: float, width: float, rgb, colour: str) -> str:
    """A made-to-measure kind for a twin of something on your desk (desk.py). Returns its name."""
    kind = f"desk_{n}"
    tall = min(max(width, 0.02), 0.06)  # a photo from above can't see height: guess from the width
    thing = "round thing" if shape == "round" else "block" if abs(length - width) < 0.012 else "box"
    if shape == "round":
        spec = dict(shape="cylinder", size=[round(max(length, width) / 2, 4), round(tall, 4)])
    else:
        spec = dict(shape="box", size=[round(length, 4), round(width, 4), round(tall, 4)])
    KINDS[kind] = dict(label=f"{colour} {thing} from your desk", mass=0.05, color=[c / 255 for c in rgb], surface=WOOD, **spec)
    return kind


def height(o: dict) -> float:
    return o["size"][2] if o["shape"] == "box" else o["size"][1]


def footprint(o: dict) -> float:
    """Radius of a circle around the object seen from above."""
    if o["shape"] == "box":
        return math.hypot(o["size"][0], o["size"][1]) / 2
    return o["size"][0]


def inertia(o: dict):
    m = o["mass"]
    if o["shape"] == "box":
        x, y, z = o["size"]
        return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12
    r, h = o["size"]
    i = m * (3 * r * r + h * h) / 12
    return i, i, m * r * r / 2


def geometry(o: dict) -> str:
    if o["shape"] == "box":
        return f"<box><size>{' '.join(map(str, o['size']))}</size></box>"
    return f"<cylinder><radius>{o['size'][0]}</radius><length>{o['size'][1]}</length></cylinder>"


def material(color, alpha=1.0) -> str:
    r, g, b = color
    return (f"<material><ambient>{r * .6:.2f} {g * .6:.2f} {b * .6:.2f} 1</ambient>"
            f"<diffuse>{r} {g} {b} 1</diffuse><specular>0.3 0.3 0.3 1</specular></material>"
            + (f"<transparency>{1 - alpha:.2f}</transparency>" if alpha < 1 else ""))


def model_sdf(kind: str, name: str, x: float, y: float, yaw: float = 0.0) -> str:
    """The <model> element for one object standing on the table."""
    o = KINDS[kind]
    h = height(o)
    ixx, iyy, izz = inertia(o)
    s = o["surface"]
    if "mesh" in o:
        visual = (f'<visual name="visual"><pose>0 0 {-h / 2:.4f} 0 0 0</pose>'
                  f'<geometry><mesh><uri>{MESH}/{o["mesh"]}.dae</uri></mesh></geometry>'
                  # the .dae carries its own colours; only see-through objects need a material here
                  f'{material(o["color"], o["alpha"]) if o.get("alpha", 1.0) < 1 else ""}</visual>')
    elif kind == "sponge":  # yellow foam with a green scrub layer on top
        sx, sy, sz = o["size"]
        visual = (f'<visual name="visual"><pose>0 0 {-0.004:.4f} 0 0 0</pose><geometry><box><size>{sx} {sy} {sz - 0.008}</size></box></geometry>'
                  f'{material(o["color"])}</visual>'
                  f'<visual name="scrub"><pose>0 0 {sz / 2 - 0.004:.4f} 0 0 0</pose><geometry><box><size>{sx} {sy} 0.008</size></box></geometry>'
                  f'{material([0.15, 0.55, 0.25])}</visual>')
    else:
        visual = f'<visual name="visual"><geometry>{geometry(o)}</geometry>{material(o["color"])}</visual>'
    plugin = ""
    if o.get("break_force"):
        plugin = (f'\n      <plugin name="fragile_{name}" filename="libarm_fragile.so">'
                  f'<break_force>{o["break_force"]}</break_force><robot_model>learn_arm</robot_model>'
                  f'<broken_color>0.30 0.26 0.26 1</broken_color></plugin>')
    static = "\n      <static>true</static>" if o.get("static") else ""
    return f"""
    <model name="{name}">{static}
      <pose>{x:.4f} {y:.4f} {TABLE_H + h / 2:.4f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <inertial><mass>{o['mass']}</mass>
          <inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="collision">
          <geometry>{geometry(o)}</geometry>
          <surface>
            <friction><ode><mu>{s['mu']}</mu><mu2>{s['mu']}</mu2></ode></friction>
            <contact><ode><kp>{s['kp']}</kp><kd>{s['kd']}</kd><min_depth>0.001</min_depth><max_vel>0.1</max_vel></ode></contact>
          </surface>
        </collision>
        {visual}
      </link>{plugin}
    </model>"""


def spawn_xml(kind: str, name: str, x: float, y: float, yaw: float = 0.0) -> str:
    """A whole SDF document for /spawn_entity."""
    return f'<?xml version="1.0"?>\n<sdf version="1.6">{model_sdf(kind, name, x, y, yaw)}\n</sdf>'


def scene_entry(kind: str, name: str, label: Optional[str] = None) -> dict:
    """What Yoru Arm's 3D view and cards need to know about an object."""
    o = KINDS[kind]
    return {
        "name": name, "kind": kind, "label": label or o["label"], "shape": o["shape"], "size": o["size"],
        "height": height(o), "color": o["color"], "alpha": o.get("alpha", 1.0),
        "fragile": bool(o.get("break_force")), "flat": bool(o.get("flat")),
        "mesh": f"/meshes/{o['mesh']}.json" if "mesh" in o else None,
    }


def catalogue() -> List[dict]:
    """Every kind, for the 'add an object' menu."""
    return [{"kind": k, "label": o["label"], "shape": o["shape"], "color": o["color"],
             "fragile": bool(o.get("break_force"))} for k, o in KINDS.items()]


def free_spot(kind: str, taken: Sequence[Tuple[float, float, float]], rng: Optional[random.Random] = None,
              tries: int = 400) -> Optional[Tuple[float, float]]:
    """
    A random place on the table for `kind` that keeps a finger's width of
    space around every object in `taken` [(x, y, radius)]: the gripper needs
    room on both sides to pick things up.
    """
    rng = rng or random.Random()
    r = footprint(KINDS[kind])
    for _ in range(tries):
        x, y = rng.uniform(*FREE_X), rng.uniform(*FREE_Y)
        if all(math.hypot(x - tx, y - ty) > r + tr + GAP for tx, ty, tr in taken):
            return x, y
    return None


def shuffle_spots(kinds: Sequence[str], rng: Optional[random.Random] = None,
                  attempts: int = 40) -> List[Optional[Tuple[float, float]]]:
    """New places for all of `kinds` at once (biggest first); the attempt that fits the most wins."""
    rng = rng or random.Random()
    order = sorted(range(len(kinds)), key=lambda i: -footprint(KINDS[kinds[i]]))
    best: List[Optional[Tuple[float, float]]] = [None] * len(kinds)
    for _ in range(attempts):
        spots: List[Optional[Tuple[float, float]]] = [None] * len(kinds)
        taken = []
        for i in order:
            spot = free_spot(kinds[i], taken, rng, tries=150)
            if spot:
                spots[i] = spot
                taken.append((*spot, footprint(KINDS[kinds[i]])))
        if sum(p is not None for p in spots) > sum(p is not None for p in best):
            best = spots
        if all(p is not None for p in best):
            break
    return best


def unique_name(kind: str, existing: Sequence[str]) -> Tuple[str, str]:
    """('egg_2', 'egg 2') for a second egg; the first one keeps the plain names."""
    if kind not in existing:
        return kind, KINDS[kind]["label"]
    n = 2
    while f"{kind}_{n}" in existing:
        n += 1
    return f"{kind}_{n}", f"{KINDS[kind]['label']} {n}"
