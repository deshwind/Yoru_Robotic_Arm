"""SO-101 support without hardware: the Feetech bus protocol (against fake servos), calibration, kinematics."""
import math
import os
import time

import pytest

from arm_control.feetech import GOAL_POSITION, TORQUE, Bus, FakeServos, checksum, packet
from arm_control.so101 import JOINTS, calibration_from_ranges, sample, to_radians, to_ticks

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "..", "..", "so101_description", "urdf", "so101.urdf")


def test_packet_format():
    # PING servo 1: FF FF 01 02 01 FB  (checksum = ~(1 + 2 + 1))
    assert packet(1, 0x01, []) == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])
    assert checksum([1, 4, 2, 56, 2]) == (~(1 + 4 + 2 + 56 + 2)) & 0xFF


def test_bus_talks_to_servos():
    bus = Bus("", serial_obj=FakeServos())
    assert all(bus.ping(i) for i in range(1, 7))
    assert not bus.ping(9)
    assert bus.read_position(3) == 2048
    bus.torque(range(1, 7), True)
    bus.sync_write(GOAL_POSITION, {1: 1500, 2: 2600})
    time.sleep(0.4)  # the fake servos move at 3000 ticks/s
    assert abs(bus.read_position(1) - 1500) <= 2 and abs(bus.read_position(2) - 2600) <= 2
    bus.write(1, TORQUE, [0])
    bus.sync_write(GOAL_POSITION, {1: 2048})
    time.sleep(0.2)
    assert abs(bus.read_position(1) - 1500) <= 2  # limp: it doesn't move


def test_calibration_round_trip():
    cal = calibration_from_ranges({j: (1000, 3000) for j in JOINTS})
    assert to_radians(cal, "elbow_flex", 2000) == 0.0  # the middle of the range is zero
    for a in (-1.0, 0.0, 0.7):
        assert abs(to_radians(cal, "elbow_flex", to_ticks(cal, "elbow_flex", a)) - a) < 2 * math.pi / 4096
    assert to_ticks(cal, "elbow_flex", 10.0) == 3000  # clamped to the real range
    cal["elbow_flex"]["dir"] = -1
    assert to_ticks(cal, "elbow_flex", 0.5) < 2000  # a joint that turns the other way


def test_trajectory_sampling():
    pts = [(1.0, [1.0, 2.0]), (2.0, [1.0, 0.0])]
    assert sample(pts, 0.5, [0.0, 0.0]) == [0.5, 1.0]
    assert sample(pts, 1.5, [0.0, 0.0]) == [1.0, 1.0]
    assert sample(pts, 9.0, [0.0, 0.0]) == [1.0, 0.0]


@pytest.mark.skipif(not os.path.exists(URDF), reason="so101_description not next to arm_control")
def test_so101_kinematics():
    from arm_control.chain import Chain
    from arm_control.so101 import reach

    ch = Chain(open(URDF).read(), "base_link", "gripper_frame_link")
    assert ch.names == JOINTS[:5]
    q, tilt = reach(ch, 0.34, 0.05, 0.05)  # far out: it can point straight down
    assert q is not None and tilt == 0
    q, tilt = reach(ch, 0.18, 0.05, 0.05)  # close to its base: only by tilting (a real limit of the SO-101)
    assert q is not None and tilt > 0
    assert math.dist(ch.fk(q)[:3, 3], (0.18, 0.05, 0.05)) < 0.002
