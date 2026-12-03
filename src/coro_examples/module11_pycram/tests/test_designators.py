"""Location and motion designators."""

import math

import pytest

from module11_pycram.location_designators import STEPS, DemoLocation
from module11_pycram.robot_control import compute_joint_angles, pitch_and_yaw


def test_number_of_solutions_per_step():
    counts = [len(list(DemoLocation(step))) for step in range(1, STEPS + 1)]
    # step 2 and 3: 5 cm in 2 mm steps; 4 and 6: 10 cm in 2 mm steps
    assert counts == [6, 26, 26, 51, 1, 51, 1, 1, 1, 1, 1, 1, 1]


def test_ground_is_the_first_solution():
    designator = DemoLocation(2)
    first = designator.ground()
    assert first.position.z == pytest.approx(next(iter(designator)).position.z)
    assert pitch_and_yaw(first)[0] == pytest.approx(math.pi)


def test_every_demo_pose_is_reachable():
    for step in range(1, STEPS + 1):
        for pose in DemoLocation(step):
            compute_joint_angles(pose)      # raises PoseUnreachable otherwise


def test_step_out_of_range():
    with pytest.raises(ValueError):
        DemoLocation(14)


def test_motion_designators_go_to_the_al5d_process_module(world):
    from pycram.process_module import simulated_robot
    from module11_pycram.motion_designators import GraspingMotion, MovingMotion
    from module11_pycram.robot_control import wrist_pose
    _, robot = world
    pose = wrist_pose(0.0, 0.2, 0.1)
    with simulated_robot:
        MovingMotion(pose).perform()
        GraspingMotion(0.02).perform()
    assert [robot.get_joint_position(name) for name in ('Joint1', 'Joint2', 'Joint3')] == \
        pytest.approx(compute_joint_angles(pose)[:3])
    assert robot.get_joint_position('Gripper') == pytest.approx(0.02)


def test_motions_need_an_execution_type(world):
    from module11_pycram.motion_designators import GraspingMotion
    with pytest.raises(RuntimeError, match='with_simulated_robot|with simulated_robot'):
        GraspingMotion(0.02).perform()
