"""
Object detection (arm_control/perception.py) on a made-up camera picture.

The picture is ray-traced here: the wrist camera at the look pose sees the
table and the flat tops of a few objects (enough for finding them, their
size, twist, colour and shape).
"""
import math

import numpy as np

from arm_control.kinematics import SCAN_POSE, camera_pose, solve_pose
from arm_control.perception import detect_objects, grasp_plan, pixel_to_table

W, H = 640, 480
K = [420.93942151, 0, 320.5, 0, 420.93942151, 240.5, 0, 0, 1]  # the simulated wrist camera


def render(objects):
    """
    objects: dicts with x, y, height (top), optional z0 (bottom, default 0),
    colour, and either r (upright cylinder) or sx, sy, yaw (box). Solid
    shapes, sides included, ray-traced from the wrist camera at the look pose.
    """
    T = camera_pose(solve_pose(*SCAN_POSE).joints)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    d_cam = np.stack([(u - K[2]) / K[0], (v - K[5]) / K[4], np.ones_like(u, float)], axis=-1)
    d = d_cam @ T[:3, :3].T  # ray directions in base_link (camera-z component = 1: s is the depth)
    o = T[:3, 3]
    depth = (0.0 - o[2]) / d[..., 2]  # the table top
    rgb = np.full((H, W, 3), 140, np.uint8)
    for obj in objects:
        z0, z1 = obj.get("z0", 0.0), obj["height"]
        ox, oy = o[0] - obj["x"], o[1] - obj["y"]
        if "r" in obj:
            # side: |(o + s d)_xy| = r, then check z; top: the disc at z1
            a = d[..., 0] ** 2 + d[..., 1] ** 2
            b = 2 * (ox * d[..., 0] + oy * d[..., 1])
            c = ox ** 2 + oy ** 2 - obj["r"] ** 2
            disc = b * b - 4 * a * c
            with np.errstate(invalid="ignore"):
                s_side = (-b - np.sqrt(disc)) / (2 * a)
            zs = o[2] + s_side * d[..., 2]
            side_ok = (disc >= 0) & (zs >= z0) & (zs <= z1)
            s_top = (z1 - o[2]) / d[..., 2]
            px, py = ox + s_top * d[..., 0], oy + s_top * d[..., 1]
            top_ok = px ** 2 + py ** 2 <= obj["r"] ** 2
            s = np.where(top_ok, s_top, np.where(side_ok, s_side, np.inf))
        else:
            # slab test in the box's own frame
            c, sn = math.cos(obj["yaw"]), math.sin(obj["yaw"])
            lo_s, hi_s = np.full(depth.shape, -np.inf), np.full(depth.shape, np.inf)
            axes = [(c * ox + sn * oy, c * d[..., 0] + sn * d[..., 1], obj["sx"] / 2, -obj["sx"] / 2),
                    (-sn * ox + c * oy, -sn * d[..., 0] + c * d[..., 1], obj["sy"] / 2, -obj["sy"] / 2),
                    (o[2], d[..., 2], z1, z0)]
            for orig, dirn, hi, lo in axes:
                with np.errstate(divide="ignore", invalid="ignore"):
                    t1, t2 = (lo - orig) / dirn, (hi - orig) / dirn
                lo_s = np.maximum(lo_s, np.minimum(t1, t2))
                hi_s = np.minimum(hi_s, np.maximum(t1, t2))
            s = np.where((hi_s >= lo_s) & (lo_s > 0), lo_s, np.inf)
        hit = s < depth
        depth[hit] = s[hit]
        rgb[hit] = obj["colour"]
    return rgb, depth.astype(np.float32), T


SCENE = [
    dict(name="red block", x=0.30, y=-0.15, height=0.04, sx=0.04, sy=0.04, yaw=0.35, colour=(215, 40, 30)),
    dict(name="blue box", x=0.36, y=0.10, height=0.05, sx=0.07, sy=0.045, yaw=-0.5, colour=(40, 90, 215)),
    dict(name="green can", x=0.25, y=0.02, height=0.10, r=0.03, colour=(50, 180, 60)),
]


def detections():
    rgb, depth, T = render(SCENE)
    return detect_objects(rgb, depth, K, T)


def nearest(dets, obj):
    return min(dets, key=lambda d: math.hypot(d.x - obj["x"], d.y - obj["y"]))


def test_finds_every_object_where_it_is():
    dets = detections()
    assert len(dets) == len(SCENE)
    for obj in SCENE:
        d = nearest(dets, obj)
        assert math.hypot(d.x - obj["x"], d.y - obj["y"]) < 0.006, obj["name"]
        assert abs(d.height - obj["height"]) < 0.005, obj["name"]


def test_sizes_colours_and_shapes():
    dets = detections()
    red, blue, can = (nearest(dets, o) for o in SCENE)
    assert red.color == "red" and blue.color == "blue" and can.color == "green"
    assert red.shape == "box" and blue.shape == "box" and can.shape == "round"
    assert abs(blue.length - 0.07) < 0.006 and abs(blue.width - 0.045) < 0.006
    assert abs(can.width - 0.06) < 0.006


def test_grip_goes_across_the_narrow_side():
    blue = nearest(detections(), SCENE[1])
    _, _, _, yaw = grasp_plan(blue)
    # the fingers close along the gripper's y axis: across the 45 mm side means
    # the gripper's x axis lies along the box's long side (yaw -0.5, or that + pi)
    diff = (yaw - SCENE[1]["yaw"] + math.pi / 2) % math.pi - math.pi / 2
    assert abs(diff) < math.radians(6)


def test_pixel_to_table_inverts_the_camera():
    T = camera_pose(solve_pose(*SCAN_POSE).joints)
    # the middle of the picture is straight below the camera, a bit behind the tool
    x, y = pixel_to_table(K[2], K[5], K, T)
    assert abs(y) < 0.005 and 0.25 < x < 0.32


# ------------------------------------------------------------------ piles
SIDE_BY_SIDE = [
    dict(name="red", x=0.30, y=-0.02, height=0.04, sx=0.04, sy=0.04, yaw=0.0, colour=(215, 40, 30)),
    dict(name="green", x=0.30, y=0.02, height=0.04, sx=0.04, sy=0.04, yaw=0.0, colour=(50, 180, 60)),
]
BRIDGE = dict(name="blue", x=0.30, y=0.0, z0=0.04, height=0.08, sx=0.04, sy=0.04, yaw=0.0, colour=(40, 90, 215))


def test_touching_blocks_are_told_apart_by_colour():
    rgb, depth, T = render(SIDE_BY_SIDE)
    dets = detect_objects(rgb, depth, K, T)
    assert len(dets) == 2
    for obj in SIDE_BY_SIDE:
        d = nearest(dets, obj)
        assert d.color == obj["name"]
        assert math.hypot(d.x - obj["x"], d.y - obj["y"]) < 0.006
        assert abs(d.width - 0.04) < 0.006 and not d.covered and d.base == 0.0


def test_block_on_top_comes_first_and_knows_what_it_stands_on():
    rgb, depth, T = render(SIDE_BY_SIDE + [BRIDGE])
    dets = detect_objects(rgb, depth, K, T)
    top = nearest(dets, BRIDGE)
    assert top.color == "blue" and abs(top.height - 0.08) < 0.005
    assert abs(top.base - 0.04) < 0.006 and not top.covered
    # the grip stays above the blocks underneath: fingertips 2.5 cm below tool0
    _, _, z, _ = grasp_plan(top)
    assert z - 0.025 > 0.04
    under = [d for d in dets if d is not top]
    assert under and all(d.covered for d in under)
