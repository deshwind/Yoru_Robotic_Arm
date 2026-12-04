"""The closer look must find a reachable spot that centres the camera on the object."""
import math
import types

from arm_control.kinematics import camera_pose, solve_pose
from arm_control.perception import pixel_to_table
from arm_control.skills import RobotSkills

K = [420.93942151, 0, 320.5, 0, 420.93942151, 240.5, 0, 0, 1]  # the simulated wrist camera
FAKE = types.SimpleNamespace(arm=types.SimpleNamespace(q=None))


def test_camera_ends_up_above_objects_across_the_table():
    # where the default objects stand, including the far ones the first look cuts off
    for x, y in [(0.42, 0.10), (0.42, -0.20), (0.30, 0.20), (0.30, -0.24), (0.47, 0.0)]:
        spot = RobotSkills.camera_spot_above(FAKE, x, y, K)
        assert spot is not None, (x, y)
        res = solve_pose(*spot[:3], 0.0, 0.0, spot[3])
        assert res.success
        c = pixel_to_table(K[2], K[5], K, camera_pose(res.joints))
        assert math.hypot(c[0] - x, c[1] - y) < 0.01


def test_unreachable_corner_gives_none():
    assert RobotSkills.camera_spot_above(FAKE, 0.62, -0.40, K) is None
