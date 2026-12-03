"""Wrist poses to joint angles, as compute-joint-angles of the Lisp tutorial."""

import math

import pytest

from module11_pycram.kinematics import WristPose, inverse_kinematics
from module11_pycram.robot import gripper_joint_values, joint_values
from module11_pycram.robot_control import (PoseUnreachable, compute_joint_angles,
                                           pitch_and_yaw, wrist_pose)


@pytest.mark.parametrize('pitch, yaw', [(math.pi, 0.0), (math.pi, math.pi / 2), (0.0, 0.3),
                                        (math.pi / 2, math.pi / 2), (math.pi, -2.0)])
def test_pitch_and_yaw_come_back_exactly(pitch, yaw):
    assert pitch_and_yaw(wrist_pose(0, 0.2, 0.1, pitch, yaw)) == pytest.approx((pitch, yaw))


@pytest.mark.parametrize('x, y, z, pitch, yaw', [
    (0.0, 0.2, 0.1, math.pi, 0.0),          # gripper down
    (-0.06, 0.175, 0.095, math.pi, math.pi / 2),
    (0.0, 0.187, 0.216, 0.0, 0.0),          # gripper up
    (0.0, 0.187, 0.040, math.pi / 2, math.pi / 2),  # sideways
])
def test_same_joints_as_module4_kinematics(x, y, z, pitch, yaw):
    # Lisp convention: the pitch is negated (the wrist bends one way) and so is the yaw (roll)
    expected = inverse_kinematics(WristPose(x * 1000, y * 1000, z * 1000,
                                            -math.degrees(pitch), -math.degrees(yaw)))
    assert compute_joint_angles(wrist_pose(x, y, z, pitch, yaw)) == pytest.approx(expected)


def test_unreachable_pose_is_a_plan_failure():
    from pycram.failures import PlanFailure
    with pytest.raises(PoseUnreachable) as error:
        compute_joint_angles(wrist_pose(0.0, 0.4, 0.1))
    assert isinstance(error.value, PlanFailure)
    assert '(0, 400, 100) mm' in str(error.value)


def test_fingers_follow_the_gripper_joint():
    values = gripper_joint_values(0.015)
    # as the <mimic> of the URDF: each finger at -0.5 * gripper + 0.015875
    assert values['right_finger_joint'] == pytest.approx(-0.5 * 0.015 + 0.015875)
    assert values['left_finger_joint'] == values['right_finger_joint']
    assert gripper_joint_values(0.1)['Gripper'] == pytest.approx(0.03175)   # clamped
    assert set(joint_values([0, 1, 2, 3, 4, 0.02])) >= {'Joint1', 'Joint5', 'Gripper'}
