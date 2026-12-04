"""
perception: find objects on the table with the wrist depth camera.

No machine learning here, just geometry, so every step is easy to follow:

  1. every depth pixel -> a 3D point in the camera frame (pinhole model:
     x = (u - cx) * depth / fx,  y = (v - cy) * depth / fy,  z = depth)
  2. camera frame -> base_link, using the arm's forward kinematics
     (kinematics.camera_pose(q))
  3. keep the points that stick up above the table top (z > 6 mm), ignore
     the tray and the robot itself
  4. group neighbouring pixels into blobs = objects
  5. measure each blob: centre, height, footprint (length x width), the
     direction of its long side, and its colour

What the objects ARE (glass? egg?) isn't known from geometry: in the
simulator the names come from Gazebo's object list (web_control), on real
hardware the cards show colour and size. Guide: docs/learn/07-seeing.md
"""

from __future__ import annotations

import base64
import io
import math
from dataclasses import asdict, dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

# Areas on the table that are not objects to pick up (base_link frame)
TRAY_BOX = ((-0.045, 0.205), (0.235, 0.485))  # x range, y range (tray 24 cm square at 0.08, 0.36)
TABLE_X = (-0.28, 0.68)
TABLE_Y = (-0.53, 0.53)
ROBOT_RADIUS = 0.10  # ignore the robot's own base
MIN_HEIGHT = 0.006  # metres above the table to count as "object"
MAX_HEIGHT = 0.20  # anything taller is the robot's own arm/gripper
MIN_PIXELS = 120


@dataclass
class Detection:
    id: int
    x: float  # centre, metres in base_link
    y: float
    height: float  # top above the table, metres
    length: float  # footprint along the long side, metres
    width: float  # footprint across (what the gripper would close on), metres
    yaw: float  # direction of the long side, radians
    round: bool  # footprint about as wide as long (cylinder / sphere / cube)
    partial: bool  # touches the edge of the image: only partly seen, numbers less reliable
    color: str
    rgb: Tuple[int, int, int]
    bbox: Tuple[int, int, int, int]  # x, y, w, h in the image (pixels)
    pixels: int
    shape: str = "box"  # outline from above: "round" or "box"
    fill: float = 1.0  # how much of its smallest surrounding circle the top fills (round ~1, square 0.64)
    base: float = 0.0  # what it stands on: 0 = the table, else the top of the object(s) under it (metres)
    covered: bool = False  # something lies on top of it: take that off first

    def summary(self) -> dict:
        d = asdict(self)
        for k in ("x", "y", "height", "length", "width"):
            d[k] = round(d[k], 3)
        d["yaw_deg"] = round(math.degrees(d.pop("yaw")))
        d.pop("pixels")
        return d


def color_name(rgb: Sequence[float]) -> str:
    """Rough human colour name from an average RGB (0-255)."""
    import colorsys

    h, s, v = colorsys.rgb_to_hsv(*(c / 255 for c in rgb))
    h *= 360
    if v < 0.18:
        return "black"
    if s < 0.18:
        return "white" if v > 0.8 else "grey"
    if s < 0.35 and v > 0.7 and 20 <= h <= 70:
        return "cream"
    for limit, name in ((15, "red"), (40, "orange"), (70, "yellow"), (165, "green"),
                        (200, "cyan"), (255, "blue"), (290, "purple"), (335, "pink"), (360, "red")):
        if h < limit:
            return name
    return "unknown"


def depth_to_points(depth: np.ndarray, K: Sequence[float], T_cam: np.ndarray) -> np.ndarray:
    """(H, W) depth in metres -> (H, W, 3) points in base_link (NaN where invalid)."""
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    h, w = depth.shape
    v, u = np.mgrid[0:h, 0:w].astype(np.float32)
    z = np.where(np.isfinite(depth) & (depth > 0.02), depth, np.nan).astype(np.float32)
    cam = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=-1)
    return cam @ T_cam[:3, :3].T.astype(np.float32) + T_cam[:3, 3].astype(np.float32)


def detect_objects(rgb: np.ndarray, depth: np.ndarray, K: Sequence[float], T_cam: np.ndarray) -> List[Detection]:
    import cv2

    P = depth_to_points(depth, K, T_cam)
    X, Y, Z = P[..., 0], P[..., 1], P[..., 2]
    with np.errstate(invalid="ignore"):
        mask = (Z > MIN_HEIGHT) & (Z < MAX_HEIGHT)
        mask &= (X > TABLE_X[0]) & (X < TABLE_X[1]) & (Y > TABLE_Y[0]) & (Y < TABLE_Y[1])
        mask &= ~((X > TRAY_BOX[0][0]) & (X < TRAY_BOX[0][1]) & (Y > TRAY_BOX[1][0]) & (Y < TRAY_BOX[1][1]))
        mask &= np.hypot(X, Y) > ROBOT_RADIUS
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)

    found = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] < MIN_PIXELS:
            continue
        sel = labels == i
        for part, base, covered in _split_pile(sel, P, rgb):
            d = _measure(part, P, rgb)
            if d is not None:
                d.base, d.covered = base, covered
                found.append(d)
    # number them left-to-right in the image, which is how people read it
    found.sort(key=lambda d: d.bbox[0] + d.bbox[2] / 2)
    for k, d in enumerate(found, 1):
        d.id = k
    return found


# Hue groups (OpenCV hue 0..180) for telling touching objects apart by colour
_HUE_EDGES = [8, 18, 33, 85, 100, 130, 150, 165]


def _colour_groups(rgb: np.ndarray) -> np.ndarray:
    """Per pixel: 0 = no clear colour (grey, white, dark), 1.. = hue group (red, orange, yellow...)."""
    import cv2

    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    h, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    g = np.digitize(h, _HUE_EDGES) + 1
    g[g == len(_HUE_EDGES) + 1] = 1  # hue wraps round: high reds are red too
    g[(sat < 70) | (val < 45)] = 0
    return g


def _split_pile(sel: np.ndarray, P: np.ndarray, rgb: np.ndarray):
    """
    One blob of "something sticking up" -> one or more objects:
    [(pixel mask, base height, covered?)]. A blob is more than one object when
      * something lies on top: there are points well below the top layer that
        are NOT just the sides of the top object (outside its footprint), or
      * two objects touch side by side: the top layer has two clear colours.
    The top objects come first; what's under them is marked covered.
    """
    import cv2

    Z = P[..., 2]
    with np.errstate(invalid="ignore"):
        zs = Z[sel & np.isfinite(Z)]
        if len(zs) < MIN_PIXELS:
            return [(sel, 0.0, False)]
        top = float(np.percentile(zs, 97))
        cap = sel & (Z > top - 0.012)
    k7 = np.ones((7, 7), np.uint8)
    # tops: the top layer, split by colour where two colours clearly meet
    groups = _colour_groups(rgb)
    tops = []
    for g in np.unique(groups[cap]):
        m = cv2.morphologyEx((cap & (groups == g)).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        tops += [lab == j for j in range(1, n) if st[j, cv2.CC_STAT_AREA] >= 60]
    if len(tops) > 1 and sum(t.sum() for t in tops) < 0.6 * cap.sum():
        tops = []  # colour noise (shading, stripes), not separate objects
    if not tops:
        tops = [cap]
    # footprint of the top layer, from above (dilated: a tall object's sides lie just inside it)
    X, Y = P[..., 0], P[..., 1]
    cap_xy = np.stack([X[cap], Y[cap]], axis=1)
    cap_xy = cap_xy[np.isfinite(cap_xy).all(axis=1)]
    with np.errstate(invalid="ignore"):
        lower = sel & (Z < top - 0.02) & np.isfinite(Z)
    outside = np.zeros_like(sel)
    if lower.any() and len(cap_xy) >= 10:
        hull = cv2.convexHull((cap_xy * 1000).astype(np.float32))
        ly, lx = np.nonzero(lower)
        for yy, xx in zip(ly, lx):  # lower points beyond the top's outline (+8 mm) are another object
            if cv2.pointPolygonTest(hull, (float(X[yy, xx] * 1000), float(Y[yy, xx] * 1000)), True) < -8:
                outside[yy, xx] = True
    if len(tops) == 1 and outside.sum() < 60:
        return [(sel, 0.0, False)]  # one object (its sides don't count)
    # the rest of the pile: visible bits of what's under or beside the tops
    rest = sel & outside
    for t in tops:
        rest &= ~cv2.dilate(t.astype(np.uint8), k7).astype(bool)
    rest = cv2.morphologyEx(rest.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(rest, connectivity=8)
    pieces = []  # (mask, its top height)
    for j in range(1, n):
        if st[j, cv2.CC_STAT_AREA] < MIN_PIXELS * 0.6:
            continue
        part = lab == j
        zt = Z[part & np.isfinite(Z)]
        pieces.append((part, float(np.percentile(zt, 97)) if len(zt) else 0.0))
    # what each top stands on: the highest of the pieces right next to it
    result = []
    for t in tops:
        near = cv2.dilate(t.astype(np.uint8), k7, iterations=4).astype(bool)
        zt = Z[t & np.isfinite(Z)]
        ttop = float(np.percentile(zt, 97)) if len(zt) else top
        below = [h for m, h in pieces if (near & m).any() and h < ttop - 0.015]
        result.append((t, max(below) if below else 0.0, False))
    for part, ptop in pieces:
        near = cv2.dilate(part.astype(np.uint8), k7, iterations=4).astype(bool)
        # under a top if that top stands at about this height and touches it
        covered = any(abs(b - ptop) < 0.012 and (near & t).any() for t, b, _ in result[:len(tops)] if b > 0)
        result.append((part, 0.0, covered))
    return result


def _measure(sel: np.ndarray, P: np.ndarray, rgb: np.ndarray) -> Optional[Detection]:
    """Position, size, twist, shape and colour of one object (its pixels in the image)."""
    import cv2

    ys, xs = np.nonzero(sel)
    if len(xs) == 0:
        return None
    bx, by = int(xs.min()), int(ys.min())
    bw, bh = int(xs.max()) - bx + 1, int(ys.max()) - by + 1
    area = int(sel.sum())
    pts = P[sel]
    pts = pts[np.isfinite(pts).all(axis=1)]
    if len(pts) < 40:
        return None
    if True:  # (keeps the measuring code below at its old indentation)
        top = float(np.percentile(pts[:, 2], 97))
        # footprint from the upper part of the object (its outline seen from above)
        upper = pts[pts[:, 2] > top * 0.5] if top > 0.02 else pts
        xy = upper[:, :2]
        centre = xy.mean(axis=0)
        cov = np.cov((xy - centre).T)
        evals, evecs = np.linalg.eigh(cov)
        major = evecs[:, 1]
        yaw = math.atan2(major[1], major[0])
        along = (xy - centre) @ major
        across = (xy - centre) @ evecs[:, 0]
        length = float(np.percentile(along, 99) - np.percentile(along, 1))
        width = float(np.percentile(across, 99) - np.percentile(across, 1))
        # The camera sees tall objects partly from the side, which drags the
        # blob's centre outwards. The top surface doesn't have that problem,
        # so take the centre from it when enough of it is visible.
        cap = pts[pts[:, 2] > top - 0.012]
        if len(cap) > 40:
            c_min, c_max = np.percentile(cap[:, :2], 2, axis=0), np.percentile(cap[:, :2], 98, axis=0)
            centre = (c_min + c_max) / 2
        else:
            mid_major = (np.percentile(along, 99) + np.percentile(along, 1)) / 2
            mid_minor = (np.percentile(across, 99) + np.percentile(across, 1)) / 2
            centre = centre + major * mid_major + evecs[:, 0] * mid_minor
        # Twist and size of the outline: the smallest rectangle around the top
        # (better than PCA for squares, whose two axes look alike)
        top_xy = (cap if len(cap) > 40 else upper)[:, :2]
        pts_mm = (top_xy * 1000).astype(np.float32)
        (_, _), (rw, rh), ang = cv2.minAreaRect(pts_mm)
        # Shape from the very top face only, compared with the smallest circle
        # around it: a round top fills ~100% of that circle, a square only
        # 2/pi = 64% (a longer box even less). Unlike a rectangle, the circle
        # doesn't depend on how the object is twisted.
        face = pts[pts[:, 2] > top - 0.005][:, :2]
        face_mm = (face * 1000).astype(np.float32) if len(face) >= 30 else pts_mm
        (_, _), radius = cv2.minEnclosingCircle(face_mm)
        fill = cv2.contourArea(cv2.convexHull(face_mm)) / max(math.pi * radius ** 2, 1e-6)
        shape = "round" if fill > 0.8 else "box"
        if rw > 0 and rh > 0:
            side = math.radians(ang) if rw >= rh else math.radians(ang) + math.pi / 2
            yaw = side
            length, width = max(rw, rh) / 1000, min(rw, rh) / 1000
        colour = rgb[sel].reshape(-1, 3).astype(float)
        bright = colour[colour.sum(axis=1) > 60]  # skip dark edge pixels
        # If a good part of the object is strongly coloured (e.g. a can's red sides
        # under a silver lid), name it by that colour rather than the washed-out average.
        mx, mn = colour.max(axis=1), colour.min(axis=1)
        vivid = colour[(mx > 50) & ((mx - mn) / np.maximum(mx, 1) > 0.35)]
        pool = vivid if len(vivid) > 0.12 * len(colour) else (bright if len(bright) else colour)
        avg = tuple(int(c) for c in pool.mean(axis=0))
        return Detection(
            id=0, x=float(centre[0]), y=float(centre[1]), height=top, length=max(length, width),
            width=min(length, width), yaw=yaw if length >= width else yaw + math.pi / 2,
            round=abs(length - width) < 0.2 * max(length, width),
            partial=bool(bx <= 1 or by <= 1 or bx + bw >= rgb.shape[1] - 1 or by + bh >= rgb.shape[0] - 1),
            color=color_name(avg), rgb=avg, shape=shape, fill=round(float(fill), 3),
            bbox=(bx, by, bw, bh), pixels=area,
        )


def annotate(rgb: np.ndarray, detections: List[Detection]) -> "Image.Image":
    """Draw a numbered box around each detection."""
    from PIL import Image, ImageDraw, ImageFont

    img = Image.fromarray(rgb).convert("RGB")
    draw = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", 18)
    except OSError:
        font = ImageFont.load_default()
    for d in detections:
        x, y, w, h = d.bbox
        draw.rectangle([x - 3, y - 3, x + w + 3, y + h + 3], outline=(155, 135, 245), width=3)
        label = f"#{d.id}"
        tx, ty = x, max(0, y - 24)
        box = draw.textbbox((tx, ty), label, font=font)
        draw.rectangle([box[0] - 3, box[1] - 2, box[2] + 3, box[3] + 2], fill=(124, 102, 232))
        draw.text((tx, ty), label, fill=(255, 255, 255), font=font)
    return img


def image_to_base64(img, fmt: str = "JPEG", quality: int = 85) -> str:
    buf = io.BytesIO()
    img.save(buf, format=fmt, quality=quality)
    return base64.standard_b64encode(buf.getvalue()).decode()


def grasp_plan(d: Detection) -> Tuple[float, float, float, float]:
    """
    Where to put tool0 to pick this object up: (x, y, z, yaw).
    The fingers close along the gripper's Y axis, so turn the gripper until
    that axis lies ACROSS the object (along its narrow side).
    """
    # Close the fingers across the object: tool X along its long side. For square
    # things either side will do, so turn as little as possible (fold to +-45 deg).
    yaw = d.yaw
    period = math.pi / 2 if d.round else math.pi
    yaw = (yaw + period / 2) % period - period / 2
    # Height of tool0 (middle of the finger pads). Two limits:
    #  - the fingertips (2 cm below tool0) must stay above the table: z >= 0.026
    #  - the gripper body (3.5 cm above tool0) must stay above the object's top
    z = max(0.026, d.height - 0.028)
    if d.base > 0:  # standing on something: fingertips (2.5 cm below tool0) stay above it
        z = max(z, d.base + 0.03)
    return d.x, d.y, z, yaw


def pixel_to_table(u: float, v: float, K: Sequence[float], T_cam: np.ndarray) -> Optional[Tuple[float, float]]:
    """Where on the table top (z = 0, base_link) does camera pixel (u, v) look? None if it looks above the horizon."""
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    ray = T_cam[:3, :3] @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    origin = T_cam[:3, 3]
    if ray[2] >= -1e-6:
        return None
    t = -origin[2] / ray[2]
    p = origin + t * ray
    return float(p[0]), float(p[1])
