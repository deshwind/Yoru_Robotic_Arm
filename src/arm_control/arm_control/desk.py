"""
Your desk -> the robot's table: find a sheet of white paper in a photo and
measure the things lying on it, in millimetres.

    found = scan(rgb)   # rgb: HxWx3 uint8 photo (any angle, as long as the whole sheet shows)
    found.objects       # [DeskObject(x_mm, y_mm, length_mm, width_mm, yaw, colour, rgb, shape), ...]

How (no machine learning, like perception.py):
  1. the paper: the biggest bright, colourless four-cornered shape
  2. straighten it: a perspective warp turns the sheet into a flat,
     top-down 1 px = 1 mm picture (A4: 297 x 210 mm), whatever angle the
     photo was taken from
  3. objects: whatever on the sheet clearly isn't paper-white
  4. each one: centre, size and twist (smallest rectangle around it),
     round or box (how much of its smallest circle it fills), colour

Coordinates: millimetres from the middle of the sheet, x along its long
side, y along its short side.
"""

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

from arm_control.perception import color_name

A4 = (297.0, 210.0)  # mm


@dataclass
class DeskObject:
    x_mm: float
    y_mm: float
    length_mm: float
    width_mm: float
    yaw: float  # radians, direction of the long side, in the sheet's frame
    colour: str
    rgb: Tuple[int, int, int]
    shape: str  # "round" or "box"


@dataclass
class DeskScan:
    corners: Optional[np.ndarray]  # 4x2 pixel corners of the sheet (None: no sheet found)
    objects: List[DeskObject] = field(default_factory=list)
    flat: Optional[np.ndarray] = None  # the straightened sheet (1 px = 1 mm)
    message: str = ""


def _order(c: np.ndarray) -> np.ndarray:
    """Corners in order: along the long side first (so the warp is landscape)."""
    s, d = c.sum(axis=1), np.diff(c, axis=1)[:, 0]
    tl, br, tr, bl = c[np.argmin(s)], c[np.argmax(s)], c[np.argmin(d)], c[np.argmax(d)]
    quad = np.array([tl, tr, br, bl], dtype=np.float32)
    if np.linalg.norm(tr - tl) < np.linalg.norm(bl - tl):  # portrait in the photo: rotate the order
        quad = np.array([tr, br, bl, tl], dtype=np.float32)
    return quad


def find_paper(rgb: np.ndarray) -> Optional[np.ndarray]:
    import cv2

    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    bright = ((hsv[..., 2] > 150) & (hsv[..., 1] < 60)).astype(np.uint8) * 255
    bright = cv2.morphologyEx(bright, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))  # fill in the objects on it
    contours, _ = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in sorted(contours, key=cv2.contourArea, reverse=True)[:3]:
        if cv2.contourArea(c) < 0.05 * rgb.shape[0] * rgb.shape[1]:
            break
        hull = cv2.convexHull(c)  # objects at the edge of the sheet make dents: the hull ignores them
        approx = cv2.approxPolyDP(hull, 0.02 * cv2.arcLength(hull, True), True)
        if len(approx) == 4:
            best = approx.reshape(4, 2).astype(np.float32)
            break
    return None if best is None else _order(best)


def scan(rgb: np.ndarray, paper_mm: Tuple[float, float] = A4) -> DeskScan:
    import cv2

    corners = find_paper(rgb)
    if corners is None:
        return DeskScan(None, message="I can't see a sheet of white paper: put one flat on the desk, all of it in view")
    W, H = int(paper_mm[0]), int(paper_mm[1])
    M = cv2.getPerspectiveTransform(corners, np.array([[0, 0], [W, 0], [W, H], [0, H]], dtype=np.float32))
    flat = cv2.warpPerspective(rgb, M, (W, H))
    # not paper: noticeably darker or more colourful than the sheet itself
    lab = cv2.cvtColor(flat, cv2.COLOR_RGB2LAB).astype(np.float32)
    paper = np.median(lab[H // 4: 3 * H // 4, W // 4: 3 * W // 4].reshape(-1, 3), axis=0)
    diff = np.linalg.norm(lab - paper, axis=2)
    mask = (diff > 28).astype(np.uint8)
    mask[:6, :] = mask[-6:, :] = 0  # the sheet's own edges
    mask[:, :6] = mask[:, -6:] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    objects = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] < 150:  # smaller than ~12 x 12 mm: crumbs, pen marks
            continue
        ys, xs = np.nonzero(labels == i)
        pts = np.stack([xs, ys], axis=1).astype(np.float32)
        (cx, cy), (rw, rh), ang = cv2.minAreaRect(pts)
        (_, _), radius = cv2.minEnclosingCircle(pts)
        fill = len(pts) / max(np.pi * radius ** 2, 1.0)
        yaw = np.radians(ang) if rw >= rh else np.radians(ang) + np.pi / 2
        colour = flat[ys, xs].astype(float)
        mx, mn = colour.max(axis=1), colour.min(axis=1)
        vivid = colour[(mx - mn) / np.maximum(mx, 1) > 0.35]
        avg = tuple(int(v) for v in (vivid if len(vivid) > 0.2 * len(colour) else colour).mean(axis=0))
        objects.append(DeskObject(
            x_mm=float(cx - W / 2), y_mm=float(H / 2 - cy), length_mm=float(max(rw, rh)), width_mm=float(min(rw, rh)),
            yaw=float(-yaw), colour=color_name(avg), rgb=avg, shape="round" if fill > 0.8 else "box"))
    msg = f"found the sheet and {len(objects)} thing(s) on it" if objects else "found the sheet, but nothing on it"
    return DeskScan(corners, objects, flat, msg)
