"""Collision model and path planner (arm_control/planning.py)."""
import numpy as np

from arm_control import scene_objects as so
from arm_control.kinematics import home_joints, solve_pose
from arm_control.planning import Obstacle, Planner, obstacles_from_scene, path_length


def default_world():
    objs = [{"name": k, "x": x, "y": y, "z": so.height(so.KINDS[k]) / 2} for k, x, y, _ in so.DEFAULT_SCENE]
    return obstacles_from_scene(objs, {k: so.KINDS[k] for k, *_ in so.DEFAULT_SCENE})


def test_home_and_look_poses_are_clear():
    p = Planner()
    p.set_world(default_world())
    assert p.in_collision(home_joints()) is None
    assert p.in_collision(solve_pose(0.336, 0.0, 0.33).joints) is None


def test_gripper_below_the_table_is_a_collision():
    p = Planner()
    assert p.in_collision(solve_pose(0.35, 0.0, 0.0).joints) == "table"


def test_arm_body_inside_an_object_is_a_collision():
    p = Planner()
    p.set_world([Obstacle("pillar", (0.30, 0.0), 0.05, 0.05, 0.40)])
    assert p.in_collision(solve_pose(0.30, 0.0, 0.20).joints) == "pillar"


def test_reaching_for_an_object_is_fine_for_teleop():
    p = Planner()
    p.set_world(default_world())
    grasp = solve_pose(0.30, -0.24, 0.026).joints  # fingers round the red block
    assert p.in_collision(grasp) is None            # wide open, the fingers fit round it...
    p.set_world(default_world(), finger_y=0.02)     # ...closed on it, they touch it
    assert p.in_collision(grasp) == "red_block"
    assert p.body_in_collision(grasp) is None       # but the arm itself is clear
    p.set_world(default_world())
    for k, x, y, _ in so.DEFAULT_SCENE:              # the right grasp height is fine for everything
        z = max(0.026, so.height(so.KINDS[k]) - 0.028)
        assert p.body_in_collision(solve_pose(x, y, z).joints) is None, k
    assert p.body_in_collision(solve_pose(0.42, 0.06, 0.05).joints) == "can"  # hand driven into the can


def test_straight_down_onto_every_object_is_clear():
    p = Planner()
    p.set_world(default_world())
    for k, x, y, _ in so.DEFAULT_SCENE:
        z = max(0.026, so.height(so.KINDS[k]) - 0.028)
        path = [solve_pose(x, y, z + 0.1 - i * 0.01).joints for i in range(11)]
        assert p.straight_line_blocked(path, [(x, y)]) is None, k


def test_plans_round_a_wall():
    p = Planner()
    qa = solve_pose(0.35, -0.20, 0.08).joints
    qb = solve_pose(0.35, 0.20, 0.08).joints
    p.set_world([Obstacle("wall", (0.35, 0.0), 0.06, 0.03, 0.20)])
    assert p.segment_free(qa, qb) == "wall"
    path = p.plan(qa, qb, seed=1)
    assert path is not None and len(path) > 2
    assert np.allclose(path[0], qa) and np.allclose(path[-1], qb)
    assert all(p.segment_free(a, b) is None for a, b in zip(path, path[1:]))
    assert path_length(path) < 6.0


def test_goal_inside_something_is_refused():
    p = Planner()
    p.set_world([Obstacle("box", (0.35, 0.0), 0.05, 0.05, 0.15)])
    assert p.plan(home_joints(), solve_pose(0.35, 0.0, 0.10).joints) is None
    assert p.last_hit == "box"


def test_can_move_away_from_what_it_touches():
    # fingers still round a block that was just put down: lifting off is allowed
    p = Planner()
    # after letting go the hand opens only 16 mm wider than the block (28 mm per finger)
    p.set_world([Obstacle("block", (0.30, 0.0), 0.02, 0.02, 0.04)], finger_y=0.028)
    start = solve_pose(0.30, 0.0, 0.026).joints
    assert p.in_collision(start) == "block"
    assert p.plan(start, home_joints()) is not None


def test_held_object_hanging_below_is_checked():
    p = Planner()
    q = solve_pose(0.35, 0.0, 0.06).joints
    assert p.in_collision(q) is None
    p.set_world([], held=(0.10, 0.02))  # a 10 cm object hanging below the fingers
    assert p.in_collision(q) == "table"
