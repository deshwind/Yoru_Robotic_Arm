"""
Tests for the IK/FK math. Run with:
    cd ~/robotic_arm && colcon test --packages-select arm_control && colcon test-result --verbose
or directly:
    cd ~/robotic_arm/src/arm_control && python3 -m pytest test -v
"""

import math
import os
import random
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

from arm_control.kinematics import (
    DEFAULT_GEOMETRY,
    JOINT_NAMES,
    forward_kinematics,
    inverse_kinematics,
)

G = DEFAULT_GEOMETRY


def test_zero_pose_points_straight_up():
    x, y, z, pitch = forward_kinematics([0, 0, 0, 0, 0])
    assert x == pytest.approx(0, abs=1e-9)
    assert y == pytest.approx(0, abs=1e-9)
    assert z == pytest.approx(G.shoulder_height + G.L1 + G.L2 + G.L3)
    assert pitch == pytest.approx(math.pi / 2)


def test_fk_ik_round_trip_random():
    """Pick random joint angles -> FK -> IK (same pitch) -> FK again: tool0 must match."""
    rng = random.Random(42)
    checked = 0
    for _ in range(2000):
        q = [rng.uniform(lo, hi) for lo, hi in G.limits]
        x, y, z, pitch = forward_kinematics(q)
        if math.hypot(x, y) < 0.02:  # skip near-singular "directly above base" poses
            continue
        for elbow_up in (True, False):
            res = inverse_kinematics(x, y, z, pitch=pitch, elbow_up=elbow_up)
            if res.success:
                x2, y2, z2, p2 = forward_kinematics(res.joints)
                assert (x2, y2, z2) == pytest.approx((x, y, z), abs=1e-6)
                assert math.cos(p2 - pitch) == pytest.approx(1.0, abs=1e-6)
                checked += 1
                break
    assert checked > 500, "too few IK solutions found - something is off"


def test_auto_pitch_reaches_typical_targets():
    for target in [(0.3, 0.0, 0.1), (0.2, 0.2, 0.2), (-0.25, 0.1, 0.3), (0.0, -0.35, 0.15)]:
        res = inverse_kinematics(*target)
        assert res.success, f"{target}: {res.message}"
        x, y, z, _ = forward_kinematics(res.joints)
        assert (x, y, z) == pytest.approx(target, abs=1e-6)


def test_unreachable_target_is_rejected():
    res = inverse_kinematics(2.0, 0.0, 0.2)
    assert not res.success
    assert "reach" in res.message


def test_geometry_matches_urdf():
    """Guard against editing the URDF without updating ArmGeometry (or vice versa)."""
    if shutil.which("xacro") is None:
        pytest.skip("xacro not on PATH (source /opt/ros/humble/setup.bash)")
    here = os.path.dirname(os.path.abspath(__file__))
    xacro_file = os.path.join(here, "..", "..", "arm_description", "urdf", "arm.urdf.xacro")
    if not os.path.exists(xacro_file):
        pytest.skip("arm_description source not found next to arm_control")
    urdf = subprocess.run(["xacro", xacro_file], check=True, capture_output=True, text=True).stdout
    root = ET.fromstring(urdf)

    def joint_z(name):
        j = root.find(f"joint[@name='{name}']")
        return float(j.find("origin").get("xyz").split()[2])

    assert joint_z("joint1") == pytest.approx(G.base_height)
    assert joint_z("joint2") == pytest.approx(G.turret_height)
    assert joint_z("joint3") == pytest.approx(G.L1)
    assert joint_z("joint4") == pytest.approx(G.L2)
    assert joint_z("joint5") == pytest.approx(G.wrist_len)
    assert joint_z("tool0_joint") == pytest.approx(G.gripper_len)

    for name, (lo, hi) in zip(JOINT_NAMES, G.limits):
        lim = root.find(f"joint[@name='{name}']/limit")
        assert float(lim.get("lower")) == pytest.approx(lo, abs=1e-6)
        assert float(lim.get("upper")) == pytest.approx(hi, abs=1e-6)


def test_orientation_round_trip():
    from arm_control.kinematics import solve_orientation, tool_orientation

    cases = [
        (0.5, -math.pi / 2, 0.3, 0.25, 0.15),
        (-1.2, 0.0, -1.0, 0.35, 0.30),
        (3.0, -0.4, 2.0, 0.20, 0.25),
    ]
    for yaw, pitch, roll, reach, height in cases:
        res = solve_orientation(yaw, pitch, roll, reach, height)
        assert res.success, res.message
        r2, p2, y2, reach2, h2 = tool_orientation(res.joints)
        for a, b in ((r2, roll), (p2, pitch), (y2, yaw)):
            assert abs(math.atan2(math.sin(a - b), math.cos(a - b))) < 1e-6
        assert abs(reach2 - reach) < 1e-6 and abs(h2 - height) < 1e-6


def test_orientation_unreachable():
    from arm_control.kinematics import solve_orientation

    assert not solve_orientation(0.0, 0.0, 0.0, 0.9, 0.2).success
