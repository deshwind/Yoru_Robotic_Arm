"""Shapes and the stroke font (arm_control/drawing.py)."""
import math

import pytest

from arm_control.drawing import FONT, SHAPES, length, shape_strokes, text_strokes


def test_every_shape_fits_its_size():
    for name in SHAPES:
        pts = [p for s in shape_strokes(name, size=0.10) for p in s]
        xs, ys = [x for x, _ in pts], [y for _, y in pts]
        assert max(xs) - min(xs) <= 0.1001 and max(ys) - min(ys) <= 0.1001, name  # 10 cm across
        assert length(shape_strokes(name)) > 0.2, name


def test_star_has_five_points_and_five_dents():
    (star,) = shape_strokes("star", size=0.10)
    radii = [round(math.hypot(x, y), 4) for x, y in star[:-1]]
    assert radii.count(0.05) == 5 and radii.count(0.02) == 5


def test_text_is_centred_and_fits():
    strokes = text_strokes("YORU ARM", max_width=0.13, max_height=0.03)
    xs = [x for s in strokes for x, _ in s]
    ys = [y for s in strokes for _, y in s]
    assert abs(min(xs) + max(xs)) < 1e-9 and max(xs) - min(xs) <= 0.13 + 1e-9
    assert max(ys) - min(ys) <= 0.03 + 1e-9


def test_font_covers_letters_and_digits():
    for c in "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789":
        assert FONT[c], c
        for line in FONT[c]:
            assert all(0 <= x <= 4 and 0 <= y <= 6 for x, y in line), c


def test_unknown_text_is_refused():
    with pytest.raises(ValueError):
        text_strokes("§§§")
