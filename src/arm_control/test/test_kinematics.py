"""
Tests for the IK/FK math. Run with:
    cd ~/robotic_arm && colcon test --packages-select arm_control && colcon test-result --verbose
or directly:
    cd ~/robotic_arm/src/arm_control && python3 -m pytest test -v
"""

import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from arm_control.kinematics import (
    CHAIN,
    HOME_POSE,
    LIMITS,
    TOOL_OFFSET,
    forward_kinematics,
    home_joints,
    inverse_kinematics,
    matrix_to_rpy,
    rot_log,
    rpy_to_matrix,
    solve_pose,
    tool_pose,
)

HERE = os.path.dirname(os.path.abspath(__file__))
DESC = os.path.join(HERE, "..", "..", "arm_description")


def test_zero_pose_points_straight_up():
    T = forward_kinematics([0] * 6)
    height = sum(j.origin[2] for j in CHAIN) + TOOL_OFFSET[2]
    assert T[:3, 3] == pytest.approx([0, 0, height])
    assert T[:3, 2] == pytest.approx([0, 0, 1])  # gripper points up


def test_rpy_round_trip():
    rng = np.random.default_rng(1)
    for _ in range(500):
        roll, yaw = rng.uniform(-math.pi, math.pi, 2)
        pitch = rng.uniform(-1.5, 1.5)
        r2, p2, y2 = matrix_to_rpy(rpy_to_matrix(roll, pitch, yaw))
        assert rpy_to_matrix(r2, p2, y2) == pytest.approx(rpy_to_matrix(roll, pitch, yaw), abs=1e-9)


def test_rpy_meaning():
    """0,0,0 points down; +pitch tips forward; +roll tips left."""
    approach = lambda r, p, y: rpy_to_matrix(r, p, y)[:, 2]
    assert approach(0, 0, 0) == pytest.approx([0, 0, -1])
    assert approach(0, math.pi / 2, 0) == pytest.approx([1, 0, 0], abs=1e-9)
    assert approach(math.pi / 2, 0, 0) == pytest.approx([0, 1, 0], abs=1e-9)


def test_rot_log_inverts_rotation():
    rng = np.random.default_rng(2)
    for _ in range(200):
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        angle = rng.uniform(0, math.pi - 1e-3)
        from arm_control.kinematics import rot_axis

        assert rot_log(rot_axis(axis, angle)) == pytest.approx(axis * angle, abs=1e-6)


def test_fk_ik_round_trip_random():
    """Random joint angles -> FK pose -> IK (from a different start) -> same pose."""
    rng = np.random.default_rng(42)
    solved = 0
    for _ in range(60):
        q = [rng.uniform(lo * 0.8, hi * 0.8) for lo, hi in LIMITS]
        T = forward_kinematics(q)
        res = inverse_kinematics(T, seed=home_joints())
        if res.success:
            T2 = forward_kinematics(res.joints)
            assert T2[:3, 3] == pytest.approx(T[:3, 3], abs=1e-3)
            assert np.linalg.norm(rot_log(T2[:3, :3] @ T[:3, :3].T)) < 1e-2
            solved += 1
    # every target came from real joint angles, so nearly all must be solvable
    assert solved >= 55, f"only {solved}/60 reachable poses solved"


def test_home_pose():
    pose = tool_pose(home_joints())
    assert pose == pytest.approx(HOME_POSE, abs=1e-3)


def test_typical_table_targets_reachable():
    for x, y in [(0.32, -0.14), (0.38, 0.0), (0.32, 0.14), (0.02, 0.30), (0.14, 0.42)]:
        for z in (0.026, 0.14):
            for yaw in (0.0, 0.7):
                res = solve_pose(x, y, z, 0, 0, yaw, seed=home_joints())
                assert res.success, f"({x}, {y}, {z}) yaw={yaw}: {res.message}"


def test_unreachable_target_is_rejected():
    res = solve_pose(1.5, 0.0, 0.2)
    assert not res.success
    assert "reach" in res.message


def _urdf():
    if shutil.which("xacro") is None:
        pytest.skip("xacro not on PATH (source /opt/ros/humble/setup.bash)")
    xacro_file = os.path.join(DESC, "urdf", "arm.urdf.xacro")
    if not os.path.exists(xacro_file):
        pytest.skip("arm_description source not found next to arm_control")
    return ET.fromstring(subprocess.run(["xacro", xacro_file], check=True, capture_output=True, text=True).stdout)


def test_geometry_matches_urdf():
    """Guard against editing the URDF without updating kinematics.py (or vice versa)."""
    root = _urdf()

    def vec(el, attr):
        return [float(v) for v in el.get(attr).split()]

    for spec in CHAIN:
        j = root.find(f"joint[@name='{spec.name}']")
        assert vec(j.find("origin"), "xyz") == pytest.approx(spec.origin), spec.name
        assert vec(j.find("axis"), "xyz") == pytest.approx(spec.axis), spec.name
        lim = j.find("limit")
        assert float(lim.get("lower")) == pytest.approx(spec.lower, abs=1e-6)
        assert float(lim.get("upper")) == pytest.approx(spec.upper, abs=1e-6)
    mount = vec(root.find("joint[@name='gripper_mount']/origin"), "xyz")[2]
    tcp = vec(root.find("joint[@name='tool0_joint']/origin"), "xyz")[2]
    assert mount + tcp == pytest.approx(TOOL_OFFSET[2])


def test_meshes_exist_for_urdf():
    root = _urdf()
    for mesh in root.iter("mesh"):
        name = os.path.basename(mesh.get("filename"))
        assert os.path.exists(os.path.join(DESC, "meshes", name)), name
        web = os.path.splitext(name)[0] + ".json"
        assert os.path.exists(os.path.join(DESC, "meshes", "web", web)), web
