"""Desk scan (arm_control/desk.py) on a made-up photo: A4 sheet seen at an angle, three things on it."""
import math

import cv2
import numpy as np

from arm_control.desk import scan

THINGS = [  # (kind, x_mm, y_mm from the sheet's middle, size, colour)
    ("box", 60, 30, (40, 40), (210, 40, 35)),
    ("round", -80, -20, (50, 50), (40, 80, 210)),
    ("box", 10, -60, (70, 30), (240, 200, 30)),
]


def photo():
    W, H = 297, 210
    sheet = np.full((H, W, 3), 245, np.uint8)
    for kind, x, y, (a, b), col in THINGS:
        cx, cy = int(W / 2 + x), int(H / 2 - y)
        if kind == "round":
            cv2.circle(sheet, (cx, cy), a // 2, col, -1)
        else:
            cv2.rectangle(sheet, (cx - a // 2, cy - b // 2), (cx + a // 2, cy + b // 2), col, -1)
    img = np.zeros((720, 960, 3), np.uint8)
    img[:] = (120, 85, 55)  # a wooden desk
    img = (img + np.random.default_rng(1).normal(0, 6, img.shape)).clip(0, 255).astype(np.uint8)
    quad = np.array([[250, 180], [760, 210], [820, 560], [190, 530]], np.float32)  # seen at an angle
    M = cv2.getPerspectiveTransform(np.array([[0, 0], [W, 0], [W, H], [0, H]], np.float32), quad)
    warped = cv2.warpPerspective(sheet, M, (960, 720))
    inside = cv2.warpPerspective(np.full((H, W), 255, np.uint8), M, (960, 720)) > 127
    img[inside] = warped[inside]
    return img


def test_finds_the_sheet_and_measures_the_things():
    found = scan(photo())
    assert found.corners is not None, found.message
    assert len(found.objects) == 3
    for kind, x, y, (a, b), col in THINGS:
        o = min(found.objects, key=lambda o: math.hypot(o.x_mm - x, o.y_mm - y))
        assert math.hypot(o.x_mm - x, o.y_mm - y) < 6, (kind, o)
        assert abs(o.length_mm - max(a, b)) < 7 and abs(o.width_mm - min(a, b)) < 7, (kind, o)
        assert o.shape == kind, (kind, o)
    colours = sorted(o.colour for o in found.objects)
    assert colours == ["blue", "red", "yellow"]


def test_no_sheet():
    img = np.full((480, 640, 3), (120, 85, 55), np.uint8)
    found = scan(img)
    assert found.corners is None and "paper" in found.message
