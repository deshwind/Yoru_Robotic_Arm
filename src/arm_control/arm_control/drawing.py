"""
What Yoru Arm can draw: shapes and single-stroke letters, as strokes
(lists of (u, v) points) in a little coordinate system on the drawing pad:
u to the right and v up, as seen by a person standing in front of the table
(looking at the robot), in metres from the middle of the pad.

    strokes = text_strokes("HELLO", max_width=0.13)
    strokes = shape_strokes("star", size=0.10)

The font is drawn on a 4 x 6 grid: each letter is one or more lines through
grid points, so the pen draws it without lifting more than it must.
"""

import math
from typing import Dict, List, Sequence, Tuple

Stroke = List[Tuple[float, float]]

_O = [(1, 0), (0, 1), (0, 5), (1, 6), (3, 6), (4, 5), (4, 1), (3, 0), (1, 0)]
_P = [(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)]
FONT: Dict[str, List[Sequence[Tuple[float, float]]]] = {
    "A": [[(0, 0), (2, 6), (4, 0)], [(1, 3), (3, 3)]],
    "B": [[(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)], [(3, 3), (4, 2), (4, 1), (3, 0), (0, 0)]],
    "C": [[(4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0), (3, 0), (4, 1)]],
    "D": [[(0, 0), (0, 6), (2, 6), (4, 4), (4, 2), (2, 0), (0, 0)]],
    "E": [[(4, 6), (0, 6), (0, 0), (4, 0)], [(0, 3), (3, 3)]],
    "F": [[(4, 6), (0, 6), (0, 0)], [(0, 3), (3, 3)]],
    "G": [[(4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0), (3, 0), (4, 1), (4, 3), (2, 3)]],
    "H": [[(0, 0), (0, 6)], [(4, 0), (4, 6)], [(0, 3), (4, 3)]],
    "I": [[(1, 6), (3, 6)], [(2, 6), (2, 0)], [(1, 0), (3, 0)]],
    "J": [[(4, 6), (4, 1), (3, 0), (1, 0), (0, 1)]],
    "K": [[(0, 0), (0, 6)], [(4, 6), (0, 2)], [(1, 3), (4, 0)]],
    "L": [[(0, 6), (0, 0), (4, 0)]],
    "M": [[(0, 0), (0, 6), (2, 3), (4, 6), (4, 0)]],
    "N": [[(0, 0), (0, 6), (4, 0), (4, 6)]],
    "O": [_O],
    "P": [_P],
    "Q": [_O, [(2, 2), (4, 0)]],
    "R": [_P, [(2, 3), (4, 0)]],
    "S": [[(4, 5), (3, 6), (1, 6), (0, 5), (0, 4), (1, 3), (3, 3), (4, 2), (4, 1), (3, 0), (1, 0), (0, 1)]],
    "T": [[(0, 6), (4, 6)], [(2, 6), (2, 0)]],
    "U": [[(0, 6), (0, 1), (1, 0), (3, 0), (4, 1), (4, 6)]],
    "V": [[(0, 6), (2, 0), (4, 6)]],
    "W": [[(0, 6), (1, 0), (2, 3), (3, 0), (4, 6)]],
    "X": [[(0, 0), (4, 6)], [(0, 6), (4, 0)]],
    "Y": [[(0, 6), (2, 3), (4, 6)], [(2, 3), (2, 0)]],
    "Z": [[(0, 6), (4, 6), (0, 0), (4, 0)]],
    "0": [_O, [(1, 1), (3, 5)]],
    "1": [[(1, 5), (2, 6), (2, 0)], [(1, 0), (3, 0)]],
    "2": [[(0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (0, 0), (4, 0)]],
    "3": [[(0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (3, 3), (4, 2), (4, 1), (3, 0), (1, 0), (0, 1)], [(1, 3), (3, 3)]],
    "4": [[(3, 0), (3, 6), (0, 2), (4, 2)]],
    "5": [[(4, 6), (0, 6), (0, 3), (3, 3), (4, 2), (4, 1), (3, 0), (0, 0)]],
    "6": [[(4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0), (3, 0), (4, 1), (4, 2), (3, 3), (0, 3)]],
    "7": [[(0, 6), (4, 6), (1, 0)]],
    "8": [[(1, 3), (0, 4), (0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (3, 3), (1, 3), (0, 2), (0, 1), (1, 0),
           (3, 0), (4, 1), (4, 2), (3, 3)]],
    "9": [[(4, 3), (1, 3), (0, 4), (0, 5), (1, 6), (3, 6), (4, 5), (4, 1), (3, 0), (1, 0)]],
    "-": [[(1, 3), (3, 3)]],
    "!": [[(2, 6), (2, 2)], [(2, 0.5), (2, 0)]],
    "?": [[(0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (2, 3), (2, 2)], [(2, 0.5), (2, 0)]],
    ".": [[(2, 0.5), (2, 0)]],
    " ": [],
}
ADVANCE = 5.5  # grid units from one letter to the next
SHAPES = ("star", "heart", "circle", "square", "triangle", "spiral")


def text_strokes(text: str, max_width: float = 0.13, max_height: float = 0.03) -> List[Stroke]:
    """Strokes for one line of text, centred on the pad. Unknown characters are skipped."""
    chars = [c for c in text.upper() if c in FONT][:12]
    if not chars:
        raise ValueError("nothing I can write: letters A-Z, digits and - ! ? . only")
    width_units = len(chars) * ADVANCE - 1.5
    unit = min(max_height / 6, max_width / width_units)
    x0, y0 = -width_units * unit / 2, -3 * unit
    strokes = []
    for i, c in enumerate(chars):
        for line in FONT[c]:
            strokes.append([(x0 + (i * ADVANCE + gx) * unit, y0 + gy * unit) for gx, gy in line])
    return strokes


def shape_strokes(name: str, size: float = 0.10) -> List[Stroke]:
    """A shape about `size` metres across, centred on the pad."""
    r = size / 2
    if name == "circle":
        return [[(r * math.cos(a), r * math.sin(a)) for a in (2 * math.pi * k / 48 for k in range(49))]]
    if name == "square":
        return [[(-r, -r), (r, -r), (r, r), (-r, r), (-r, -r)]]
    if name == "triangle":
        pts = [(r * math.cos(math.pi / 2 + 2 * math.pi * k / 3), r * math.sin(math.pi / 2 + 2 * math.pi * k / 3)) for k in range(4)]
        return [pts]
    if name == "star":
        pts = []
        for k in range(11):
            rr = r if k % 2 == 0 else r * 0.4
            a = math.pi / 2 + math.pi * k / 5
            pts.append((rr * math.cos(a), rr * math.sin(a)))
        return [pts]
    if name == "heart":
        pts = []
        for k in range(61):
            t = 2 * math.pi * k / 60
            x = 16 * math.sin(t) ** 3
            y = 13 * math.cos(t) - 5 * math.cos(2 * t) - 2 * math.cos(3 * t) - math.cos(4 * t)
            pts.append((x, y + 2))
        far = max(math.hypot(x, y) for x, y in pts)  # scale so it fits inside the size
        return [[(x / far * r, y / far * r) for x, y in pts]]
    if name == "spiral":
        return [[(r * t / 60 * math.cos(t / 60 * 6 * math.pi), r * t / 60 * math.sin(t / 60 * 6 * math.pi)) for t in range(61)]]
    raise ValueError(f"I can draw: {', '.join(SHAPES)}")


def length(strokes: List[Stroke]) -> float:
    """Total pen-down distance (metres)."""
    return sum(math.dist(a, b) for s in strokes for a, b in zip(s, s[1:]))
