"""The inverse kinematics (pure Python; the same as module 11's)."""

import math

import pytest

from module11_pycram.kinematics import (UnreachablePose, WristPose, forward_kinematics,
                                        inverse_kinematics)


@pytest.mark.parametrize('x, y, z', [(0, 200, 100), (-60, 175, 95), (100, 187, 210)])
def test_forward_kinematics_inverts_inverse(x, y, z):
    joints = inverse_kinematics(WristPose(x, y, z))
    assert forward_kinematics(joints) == pytest.approx((x, y, z), abs=1e-6)


def test_home_is_upper_arm_up_forearm_forward():
    # Joint2 = 90 deg, Joint3 = -90 deg: wrist at the elbow height, one forearm in front
    assert forward_kinematics((0.0, math.pi / 2, -math.pi / 2)) == pytest.approx((-3.36, 192.649, 217.508))


def test_out_of_reach():
    with pytest.raises(UnreachablePose):
        inverse_kinematics(WristPose(0, 400, 100))


def test_pointing_down_too_high_breaks_the_wrist_limit():
    # a little above the slide height of the Lisp demo: Joint4 would need about -91 degrees
    with pytest.raises(UnreachablePose, match='Joint4'):
        inverse_kinematics(WristPose(10, 187, 220, pitch=-180))
