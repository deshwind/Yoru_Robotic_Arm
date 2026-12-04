"""Object catalogue and scene editor helpers (arm_control/scene_objects.py)."""
import math
import random
import xml.etree.ElementTree as ET

from arm_control import scene_objects as so


def test_every_kind_makes_valid_sdf():
    for kind in so.KINDS:
        root = ET.fromstring(so.spawn_xml(kind, kind + "_2", 0.3, 0.0, 0.5))
        model = root.find("model")
        assert model is not None and model.get("name") == kind + "_2"
        assert model.find("link/collision") is not None
        fragile = model.find("plugin") is not None
        assert fragile == bool(so.KINDS[kind].get("break_force")), kind


def test_objects_stand_on_the_table():
    for kind in so.KINDS:
        root = ET.fromstring(so.spawn_xml(kind, kind, 0.3, 0.0))
        z = float(root.find("model/pose").text.split()[2])
        assert math.isclose(z, so.TABLE_H + so.height(so.KINDS[kind]) / 2, abs_tol=1e-4), kind


def test_unique_names():
    assert so.unique_name("egg", ["glass"]) == ("egg", "egg")
    assert so.unique_name("egg", ["egg"]) == ("egg_2", "egg 2")
    assert so.unique_name("egg", ["egg", "egg_2"]) == ("egg_3", "egg 3")


def test_free_spot_keeps_room_for_the_fingers():
    rng = random.Random(3)
    taken = []
    for _ in range(8):
        spot = so.free_spot("red_block", taken, rng)
        assert spot is not None
        x, y = spot
        assert so.FREE_X[0] <= x <= so.FREE_X[1] and so.FREE_Y[0] <= y <= so.FREE_Y[1]
        r = so.footprint(so.KINDS["red_block"])
        assert all(math.hypot(x - tx, y - ty) > r + tr + so.GAP for tx, ty, tr in taken)
        taken.append((x, y, r))


def test_shuffle_fits_the_default_table_plus_extras():
    kinds = [k for k, *_ in so.DEFAULT_SCENE] + ["egg", "yellow_block", "tea_box"]
    spots = so.shuffle_spots(kinds, random.Random(1))
    assert all(s is not None for s in spots)
