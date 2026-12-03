#!/usr/bin/env python3
"""
Generate the arm's 3D meshes (cobot look: white housings, orange joint rings).

    cd ~/robotic_arm/src/arm_description && python3 scripts/make_meshes.py
    python3 scripts/make_meshes.py --preview   # also writes meshes/preview.png

Every shape is built from code (revolved profiles + boxes), so there is no CAD
file to keep in sync. Two outputs per link, from the same triangles:

  meshes/<link>.dae        Collada with colours  -> Gazebo and RViz
  meshes/web/<link>.json   positions/normals      -> the Yoru Arm web 3D view

Each mesh is authored in its LINK's frame (origin on the joint axis, +Z along
the arm at the all-zero pose), so the URDF uses them with no extra offset.
The numbers here must agree with arm.urdf.xacro (joint spacing) - see the
DIMENSIONS block below.
"""

import argparse
import json
import math
import os

import numpy as np

# ----------------------------------------------------------------- colours ---
WHITE = (0.93, 0.93, 0.91)
ORANGE = (0.96, 0.36, 0.22)
CAP = (0.84, 0.85, 0.86)
GREY = (0.66, 0.67, 0.69)
SILVER = (0.74, 0.75, 0.77)
DARK = (0.17, 0.17, 0.19)
TABLE_TOP = (0.80, 0.77, 0.71)
TABLE_LEG = (0.30, 0.31, 0.33)
TRAY = (0.33, 0.45, 0.62)

# -------------------------------------------------------------- DIMENSIONS ---
# Joint spacing (keep in sync with arm.urdf.xacro and kinematics.py)
J1_Z = 0.10  # table top -> joint1 (base yaw)
J2_Z = 0.10  # joint1 -> joint2 (shoulder)
L1 = 0.28  # joint2 -> joint3 (upper arm)
L2 = 0.24  # joint3 -> joint4 (forearm)
D5 = 0.075  # joint4 -> joint5 (wrist 2)
D6 = 0.075  # joint5 -> joint6 (wrist 3)
FLANGE = 0.020  # joint6 -> gripper mount
GRIP_BODY = 0.052  # gripper mount -> finger carriages
FINGER_LEN = 0.055
# Table (in base_link frame: top surface at z = 0)
TABLE_X = (-0.30, 0.70)
TABLE_Y = (-0.55, 0.55)
TABLE_T = 0.04
TABLE_H = 0.75
TRAY_C = (0.08, 0.36)  # tray centre
TRAY_SIZE = 0.24
TRAY_WALL = (0.006, 0.035)  # thickness, height


# ============================================================== primitives ===
class Part:
    """One single-colour triangle mesh."""

    def __init__(self, v, n, f, color):
        self.v = np.asarray(v, float)
        self.n = np.asarray(n, float)
        self.f = np.asarray(f, int)
        self.color = color

    def transformed(self, R=np.eye(3), t=(0, 0, 0)):
        return Part(self.v @ R.T + np.asarray(t), self.n @ R.T, self.f, self.color)


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


Z_TO_Y = rot_x(-math.pi / 2)  # maps +Z onto +Y (for drums on pitch joints)
Z_TO_X = rot_y(math.pi / 2)  # maps +Z onto +X


def revolve(profile, color, segments=56, smooth=True):
    """
    Spin a 2D profile [(r, z), ...] around the Z axis.
    smooth=True averages normals between profile segments (curved surfaces);
    use separate revolve() calls where you want a sharp edge.
    """
    prof = np.asarray(profile, float)
    m = len(prof)
    # 2D outward normal of each profile segment
    seg_n = []
    for i in range(m - 1):
        dr, dz = prof[i + 1] - prof[i]
        length = math.hypot(dr, dz) or 1.0
        seg_n.append((dz / length, -dr / length))  # rotate tangent by -90 deg
    seg_n = np.array(seg_n)

    verts, norms, faces = [], [], []
    th = np.linspace(0, 2 * math.pi, segments, endpoint=False)
    cos_t, sin_t = np.cos(th), np.sin(th)

    def ring(r, z, nr, nz):
        base = len(verts)
        for c, s in zip(cos_t, sin_t):
            verts.append((r * c, r * s, z))
            norms.append((nr * c, nr * s, nz))
        return base

    for i in range(m - 1):
        if smooth:
            n0 = seg_n[max(i - 1, 0)] + seg_n[i] if i > 0 else seg_n[i]
            n1 = seg_n[i] + seg_n[i + 1] if i + 1 < m - 1 else seg_n[i]
        else:
            n0 = n1 = seg_n[i]
        n0 = n0 / (np.linalg.norm(n0) or 1)
        n1 = n1 / (np.linalg.norm(n1) or 1)
        a = ring(prof[i][0], prof[i][1], *n0)
        b = ring(prof[i + 1][0], prof[i + 1][1], *n1)
        for k in range(segments):
            k2 = (k + 1) % segments
            faces.append((a + k, a + k2, b + k2))
            faces.append((a + k, b + k2, b + k))
    return Part(verts, norms, faces, color)


def disc(r, z, color, up=True, segments=56, r_in=0.0):
    """Flat disc (or annulus with r_in > 0) at height z, facing +Z (up) or -Z."""
    prof = [(r_in, z), (r, z)] if not up else [(r, z), (r_in, z)]
    return revolve(prof, color, segments, smooth=False)


def fillet_profile(r, z0, z1, f, steps=5):
    """Side profile of a cylinder r, z0..z1 with rounded edges (radius f), closed at both ends."""
    pts = [(0.0, z0)]
    for k in range(steps + 1):  # bottom fillet
        a = -math.pi / 2 + (math.pi / 2) * k / steps
        pts.append((r - f + f * math.cos(a), z0 + f + f * math.sin(a)))
    for k in range(steps + 1):  # top fillet
        a = (math.pi / 2) * k / steps
        pts.append((r - f + f * math.cos(a), z1 - f + f * math.sin(a)))
    pts.append((0.0, z1))
    return pts


def rounded_cylinder(r, z0, z1, color, f=0.006, segments=56):
    return revolve(fillet_profile(r, z0, z1, f), color, segments)


def tube(r, z0, z1, color, segments=56):
    """Open-ended cylinder side wall (ends hidden inside drums)."""
    n = max(1, int(math.ceil((z1 - z0) / 0.02)))  # short rings keep triangles well-shaped
    return revolve([(r, z0 + (z1 - z0) * k / n) for k in range(n + 1)], color, segments, smooth=False)


def box(lo, hi, color):
    """Axis-aligned box from corner lo to corner hi, flat-shaded."""
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    faces_def = [
        ((1, 0, 0), [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)]),
        ((-1, 0, 0), [(x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)]),
        ((0, 1, 0), [(x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)]),
        ((0, -1, 0), [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)]),
        ((0, 0, 1), [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]),
        ((0, 0, -1), [(x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0)]),
    ]
    v, n, f = [], [], []
    for normal, quad in faces_def:
        b = len(v)
        v += quad
        n += [normal] * 4
        f += [(b, b + 1, b + 2), (b, b + 2, b + 3)]
    return Part(v, n, f, color)


def joint_drum(r, half_w, axis, center=(0, 0, 0), ring_w=0.007, cap_r_frac=0.66):
    """
    Cobot joint housing: a white drum around a joint axis with an orange ring
    and light cap on both end faces (the look in the photos).
    """
    R = {"x": Z_TO_X, "y": Z_TO_Y, "z": np.eye(3)}[axis]
    cap_r = r * cap_r_frac
    parts = [
        rounded_cylinder(r, -half_w, half_w, WHITE, f=0.008),
        # orange rim rings, standing 2 mm proud of each face
        # (profile direction sets which way a surface faces: keep "outside" on the left)
        revolve([(r - 0.002, half_w + 0.002), (cap_r, half_w + 0.002)], ORANGE, smooth=False),
        revolve([(r - 0.002, half_w - ring_w), (r - 0.002, half_w + 0.002)], ORANGE, smooth=False),
        revolve([(cap_r, -half_w - 0.002), (r - 0.002, -half_w - 0.002)], ORANGE, smooth=False),
        revolve([(r - 0.002, -half_w - 0.002), (r - 0.002, -half_w + ring_w)], ORANGE, smooth=False),
        # flat caps in the middle of each face
        disc(cap_r, half_w + 0.0015, CAP, up=True),
        disc(cap_r, -half_w - 0.0015, CAP, up=False),
    ]
    return [p.transformed(R, center) for p in parts]


def collar(r, z0, z1, color=GREY):
    return [revolve([(r, z0), (r, z1)], color, smooth=False),
            disc(r, z1, color, up=True, r_in=r * 0.8), disc(r, z0, color, up=False, r_in=r * 0.8)]


# ================================================================== links ===
def base_link():
    flare = [(0.0, 0.0), (0.088, 0.0), (0.088, 0.006), (0.084, 0.011), (0.076, 0.018),
             (0.068, 0.027), (0.062, 0.040), (0.0595, 0.056), (0.0585, 0.088)]
    return [
        revolve(flare, WHITE),
        disc(0.0585, 0.088, WHITE),
        revolve([(0.0598, 0.088), (0.0598, 0.095)], ORANGE, smooth=False),
        disc(0.0598, 0.095, ORANGE, r_in=0.052),
    ]


def link1():
    # column turning with joint1; its top hides inside the shoulder drum
    return [rounded_cylinder(0.054, -0.006, J2_Z, WHITE, f=0.004)]


def link2():
    return (joint_drum(0.064, 0.060, "y")
            + [tube(0.043, 0.0, L1, WHITE)]
            + collar(0.0465, 0.060, 0.074) + collar(0.0465, L1 - 0.072, L1 - 0.058))


def link3():
    return (joint_drum(0.057, 0.054, "y")
            + [tube(0.037, 0.0, L2, WHITE)]
            + collar(0.040, 0.054, 0.066) + collar(0.040, L2 - 0.060, L2 - 0.048))


def link4():
    return joint_drum(0.048, 0.047, "y") + [tube(0.041, 0.0, D5, WHITE)]


def link5():
    return joint_drum(0.047, 0.046, "x") + [tube(0.041, 0.0, D6 - 0.004, WHITE),
                                            disc(0.041, D6 - 0.004, WHITE)]


def link6():
    # rotating tool flange: orange ring + silver plate
    return [
        revolve([(0.0415, 0.0), (0.0415, 0.006)], ORANGE, smooth=False),
        disc(0.0415, 0.0, ORANGE, up=False),
        disc(0.0415, 0.006, ORANGE, r_in=0.034),
        rounded_cylinder(0.034, 0.006, FLANGE, SILVER, f=0.002),
    ]


def gripper_base():
    return [
        rounded_cylinder(0.034, 0.0, 0.006, DARK, f=0.0015),  # adapter plate
        box((-0.030, -0.046, 0.006), (0.030, 0.046, 0.040), SILVER),  # body
        box((-0.031, -0.044, 0.012), (0.031, 0.044, 0.034), GREY),  # side cover inset
        box((-0.022, -0.058, 0.040), (0.022, 0.058, GRIP_BODY), DARK),  # finger rail
        box((-0.032, -0.012, 0.016), (-0.030, 0.012, 0.030), ORANGE),  # status light strip
    ]


def finger():
    """Left finger in its own frame: inner (gripping) face at y = 0, body towards +y."""
    return [
        box((-0.017, 0.000, -0.011), (0.017, 0.022, 0.000), DARK),  # carriage in the rail
        box((-0.012, 0.004, 0.000), (0.012, 0.016, 0.022), SILVER),  # upper plate
        box((-0.010, 0.003, 0.016), (0.010, 0.013, FINGER_LEN), SILVER),  # finger blade
        box((-0.009, 0.000, 0.022), (0.009, 0.003, FINGER_LEN - 0.002), DARK),  # rubber pad
    ]


def table():
    x0, x1 = TABLE_X
    y0, y1 = TABLE_Y
    parts = [box((x0, y0, -TABLE_T), (x1, y1, 0.0), TABLE_TOP)]
    for lx in (x0 + 0.05, x1 - 0.05):
        for ly in (y0 + 0.05, y1 - 0.05):
            parts.append(box((lx - 0.025, ly - 0.025, -TABLE_H), (lx + 0.025, ly + 0.025, -TABLE_T), TABLE_LEG))
    cx, cy = TRAY_C
    h, (t, wh) = TRAY_SIZE / 2, TRAY_WALL
    parts += [
        box((cx - h, cy - h, 0.0), (cx + h, cy + h, t), TRAY),
        box((cx - h, cy - h, t), (cx + h, cy - h + t, wh), TRAY),
        box((cx - h, cy + h - t, t), (cx + h, cy + h, wh), TRAY),
        box((cx - h, cy - h + t, t), (cx - h + t, cy + h - t, wh), TRAY),
        box((cx + h - t, cy - h + t, t), (cx + h, cy + h - t, wh), TRAY),
    ]
    return parts


def camera():
    """Wrist depth camera, in camera_link (lens looks along +Z, same as the gripper)."""
    return [
        box((-0.009, -0.026, -0.012), (0.009, 0.026, 0.010), DARK),
        box((-0.026, -0.008, -0.004), (-0.009, 0.008, 0.004), GREY),  # bracket back to the gripper body
        rounded_cylinder(0.0065, 0.010, 0.014, (0.08, 0.08, 0.1), f=0.001).transformed(t=(0, -0.012, 0)),
        rounded_cylinder(0.0065, 0.010, 0.014, (0.08, 0.08, 0.1), f=0.001).transformed(t=(0, 0.012, 0)),
        disc(0.0035, 0.0145, (0.25, 0.45, 0.85)).transformed(t=(0, -0.012, 0)),
        box((-0.0095, -0.004, -0.004), (-0.009, 0.004, 0.004), ORANGE),
    ]


# ------------------------------------------------------- objects to pick ---
# Authored with their base on z = 0 (the world file shifts them up by half
# their height, because Gazebo puts a model's origin at its centre).
GLASS = (0.82, 0.92, 0.98)


def glass():
    h, r0, r1, t = 0.09, 0.026, 0.030, 0.0025
    return [
        revolve([(r0, 0.0), (r1, h)], GLASS, smooth=False),  # outside wall
        revolve([(r1 - t, h), (r0 - t, 0.006)], GLASS, smooth=False),  # inside wall
        revolve([(r1, h), (r1 - t, h)], GLASS, smooth=False),  # rim
        disc(r0, 0.0, GLASS, up=False),
        disc(r0 - t, 0.006, GLASS),
    ]


def egg():
    pts = []
    for k in range(25):
        a = math.pi * k / 24
        z = 0.0275 * (1 - math.cos(a))
        r = 0.0215 * math.sin(a) * (1 - 0.12 * math.cos(a))  # fatter at the bottom
        pts.append((r, z))
    pts[0], pts[-1] = (0.0, 0.0), (0.0, 0.055)
    return [revolve(pts, (0.96, 0.91, 0.80))]


def can():
    r, h = 0.033, 0.115
    silver, red = (0.78, 0.79, 0.81), (0.80, 0.12, 0.12)
    return [
        revolve([(0.0, 0.0), (r - 0.004, 0.0), (r, 0.006)], silver),
        revolve([(r, 0.006), (r, 0.012)], silver, smooth=False),
        revolve([(r, 0.012), (r, h - 0.012)], red, smooth=False),
        revolve([(r, h - 0.012), (r, h - 0.006), (r - 0.004, h)], silver),
        disc(r - 0.004, h, silver),
        revolve([(r + 0.0004, 0.04), (r + 0.0004, 0.075)], (0.95, 0.95, 0.95), smooth=False),  # label stripe
    ]


LINKS = {
    "base_link": base_link, "link1": link1, "link2": link2, "link3": link3, "link4": link4,
    "link5": link5, "link6": link6, "gripper_base": gripper_base, "finger": finger, "table": table,
    "camera": camera, "glass": glass, "egg": egg, "can": can,
}


# ================================================================ writers ===
def check_winding(name, parts):
    """Each triangle's winding must agree with its normals, or Gazebo culls it as a back face."""
    bad = 0
    for p in parts:
        t = p.v[p.f]
        geo = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        bad += int(np.sum(np.einsum("ij,ij->i", geo, p.n[p.f].sum(axis=1)) < 0))
    if bad:
        raise SystemExit(f"{name}: {bad} triangles face the wrong way")


def merge_by_color(parts):
    groups = {}
    for p in parts:
        groups.setdefault(p.color, []).append(p)
    out = []
    for color, ps in groups.items():
        v, n, f, off = [], [], [], 0
        for p in ps:
            v.append(p.v)
            n.append(p.n)
            f.append(p.f + off)
            off += len(p.v)
        out.append(Part(np.vstack(v), np.vstack(n), np.vstack(f), color))
    return out


def write_dae(path, name, parts):
    fmt = lambda a: " ".join(f"{x:.5f}".rstrip("0").rstrip(".") if x else "0" for x in a.ravel())
    effects, materials, geoms, binds = [], [], [], []
    for i, p in enumerate(parts):
        r, g, b = p.color
        amb = f"{r * 0.55:.3f} {g * 0.55:.3f} {b * 0.55:.3f} 1"
        effects.append(f"""<effect id="e{i}"><profile_COMMON><technique sid="common"><phong>
<ambient><color>{amb}</color></ambient><diffuse><color>{r:.3f} {g:.3f} {b:.3f} 1</color></diffuse>
<specular><color>0.25 0.25 0.25 1</color></specular><shininess><float>24</float></shininess>
</phong></technique></profile_COMMON></effect>""")
        materials.append(f'<material id="m{i}"><instance_effect url="#e{i}"/></material>')
        nv, nf = len(p.v), len(p.f)
        geoms.append(f"""<geometry id="g{i}"><mesh>
<source id="g{i}-p"><float_array id="g{i}-pa" count="{nv * 3}">{fmt(p.v)}</float_array>
<technique_common><accessor source="#g{i}-pa" count="{nv}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="g{i}-n"><float_array id="g{i}-na" count="{nv * 3}">{fmt(p.n)}</float_array>
<technique_common><accessor source="#g{i}-na" count="{nv}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<vertices id="g{i}-v"><input semantic="POSITION" source="#g{i}-p"/><input semantic="NORMAL" source="#g{i}-n"/></vertices>
<triangles material="s{i}" count="{nf}"><input semantic="VERTEX" source="#g{i}-v" offset="0"/><p>{" ".join(map(str, p.f.ravel()))}</p></triangles>
</mesh></geometry>""")
        binds.append(f"""<instance_geometry url="#g{i}"><bind_material><technique_common>
<instance_material symbol="s{i}" target="#m{i}"/></technique_common></bind_material></instance_geometry>""")
    doc = f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><contributor><authoring_tool>make_meshes.py</authoring_tool></contributor><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_effects>{"".join(effects)}</library_effects>
<library_materials>{"".join(materials)}</library_materials>
<library_geometries>{"".join(geoms)}</library_geometries>
<library_visual_scenes><visual_scene id="scene"><node id="{name}" name="{name}">{"".join(binds)}</node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""
    with open(path, "w") as fh:
        fh.write(doc)


def write_web_json(path, parts):
    out = []
    for p in parts:
        out.append({
            "color": [round(c, 3) for c in p.color],
            "positions": [round(float(x), 4) for x in p.v.ravel()],
            "normals": [round(float(x), 3) for x in p.n.ravel()],
            "indices": [int(i) for i in p.f.ravel()],
        })
    with open(path, "w") as fh:
        json.dump(out, fh, separators=(",", ":"))


def preview(path, meshes):
    """Render the arm in a bent pose with matplotlib so the look can be checked without Gazebo."""
    def T(R=np.eye(3), t=(0, 0, 0)):
        M = np.eye(4)
        M[:3, :3] = R
        M[:3, 3] = t
        return M

    def rz(a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    q = [0.5, 0.75, 1.15, 1.05, 0.0, 0.3]  # a "reaching down to the table" pose
    w = 0.03  # finger opening
    chain = [
        ("base_link", T()),
        ("link1", T(rz(q[0]), (0, 0, J1_Z))),
        ("link2", T(rot_y(q[1]), (0, 0, J2_Z))),
        ("link3", T(rot_y(q[2]), (0, 0, L1))),
        ("link4", T(rot_y(q[3]), (0, 0, L2))),
        ("link5", T(rot_x(q[4]), (0, 0, D5))),
        ("link6", T(rz(q[5]), (0, 0, D6))),
        ("gripper_base", T(t=(0, 0, FLANGE))),
    ]
    poses, M = {}, np.eye(4)
    for name, local in chain:
        M = M @ local
        poses[name] = M
    poses["finger_l"] = poses["gripper_base"] @ T(t=(0, w, GRIP_BODY))
    poses["finger_r"] = poses["gripper_base"] @ T(rz(math.pi), (0, -w, GRIP_BODY))
    poses["table"] = np.eye(4)
    poses["camera"] = poses["gripper_base"] @ T(t=(0.055, 0, 0.022))

    # Tiny software renderer: orthographic camera + z-buffer + Gouraud shading.
    from PIL import Image

    light = np.array([0.45, -0.55, 0.7])
    light /= np.linalg.norm(light)
    az, el = math.radians(-55), math.radians(22)
    d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])  # towards camera
    right = np.cross([0, 0, 1], d)
    right /= np.linalg.norm(right)
    up = np.cross(d, right)
    cam = np.array([right, up, -d])  # rows: screen x, screen y, depth (bigger = farther)
    S, Wpx, Hpx, SS = 1050, 900, 900, 2  # px per metre, image size, supersampling
    W, H = Wpx * SS, Hpx * SS
    zbuf = np.full((H, W), np.inf)
    img = np.empty((H, W, 3))
    img[:] = (0.98, 0.98, 0.99)
    centre = np.array([0.12, 0.0, 0.30])
    for key, M in poses.items():
        mesh_name = "finger" if key.startswith("finger") else key
        for p in meshes[mesh_name]:
            v = p.v @ M[:3, :3].T + M[:3, 3]
            n = p.n @ M[:3, :3].T
            shade = 0.40 + 0.60 * np.clip(n @ light, 0, 1) + 0.12 * np.clip(n @ d, 0, 1) ** 8
            vcol = np.clip(np.outer(shade, p.color), 0, 1)
            c = (v - centre) @ cam.T
            sx = W / 2 + c[:, 0] * S * SS
            sy = H / 2 - c[:, 1] * S * SS
            for a, b, e in p.f:
                x0, x1 = int(max(min(sx[a], sx[b], sx[e]), 0)), int(min(max(sx[a], sx[b], sx[e]) + 1, W))
                y0, y1 = int(max(min(sy[a], sy[b], sy[e]), 0)), int(min(max(sy[a], sy[b], sy[e]) + 1, H))
                if x0 >= x1 or y0 >= y1:
                    continue
                den = (sy[b] - sy[e]) * (sx[a] - sx[e]) + (sx[e] - sx[b]) * (sy[a] - sy[e])
                if abs(den) < 1e-9:
                    continue
                X, Y = np.meshgrid(np.arange(x0, x1) + 0.5, np.arange(y0, y1) + 0.5)
                w0 = ((sy[b] - sy[e]) * (X - sx[e]) + (sx[e] - sx[b]) * (Y - sy[e])) / den
                w1 = ((sy[e] - sy[a]) * (X - sx[e]) + (sx[a] - sx[e]) * (Y - sy[e])) / den
                w2 = 1 - w0 - w1
                inside = (w0 >= 0) & (w1 >= 0) & (w2 >= 0)
                if not inside.any():
                    continue
                z = w0 * c[a, 2] + w1 * c[b, 2] + w2 * c[e, 2]
                zb = zbuf[y0:y1, x0:x1]
                win = inside & (z < zb)
                zb[win] = z[win]
                col = (w0[..., None] * vcol[a] + w1[..., None] * vcol[b] + w2[..., None] * vcol[e])
                img[y0:y1, x0:x1][win] = col[win]
    out = Image.fromarray((img * 255).astype(np.uint8))
    out.resize((Wpx, Hpx), Image.LANCZOS).save(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--preview", action="store_true", help="also render meshes/preview.png")
    args = ap.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, "..", "meshes")
    os.makedirs(os.path.join(out, "web"), exist_ok=True)
    meshes = {}
    for name, fn in LINKS.items():
        parts = merge_by_color(fn())
        check_winding(name, parts)
        meshes[name] = parts
        write_dae(os.path.join(out, f"{name}.dae"), name, parts)
        write_web_json(os.path.join(out, "web", f"{name}.json"), parts)
        tris = sum(len(p.f) for p in parts)
        print(f"{name:13s} {tris:6d} triangles, {len(parts)} colours")
    if args.preview:
        preview(os.path.join(out, "preview.png"), meshes)
        print("wrote meshes/preview.png")


if __name__ == "__main__":
    main()
