"""The four exercises end to end in the CoraPlex world (slow: each builds the apartment)."""

import numpy as np
import pytest

from pr2_pick_place_exercises import plans, poses
from pr2_pick_place_exercises.world import BOTTLE_BODY

DESTINATIONS = {1: poses.FINAL_OBJECT_DESTINATION, 2: poses.FINAL_OBJECT_DESTINATION,
                3: poses.FINAL_OBJECT_DESTINATION, 4: poses.SINK_DESTINATION}


@pytest.fixture(scope='module')
def run_exercise():
    """Run each exercise once, however many tests look at it."""
    sessions = {}

    def run(number):
        if number not in sessions:
            sessions[number] = plans.EXERCISES[number](session=plans.Session(verbose=False))
        return sessions[number]
    return run


def bottle_position(session):
    body = session.world.get_body_by_name(BOTTLE_BODY)
    return body.global_pose.to_np()[:3, 3]


def values(session, kind):
    return [value for k, value in session.events if k == kind]


@pytest.mark.parametrize('number', [1, 2, 3, 4])
def test_exercise_moves_the_bottle_to_its_destination(run_exercise, number):
    session = run_exercise(number)
    (x, y, z), _ = DESTINATIONS[number]
    np.testing.assert_allclose(bottle_position(session), (x, y, z), atol=0.05)
    assert values(session, 'detected')
    assert values(session, 'placed')


def test_exercise_1_turns_the_head_and_changes_the_arm(run_exercise):
    session = run_exercise(1)
    # the downward look misses the bottle; the head turns forward again, then left, and sees it
    assert values(session, 'look')[:3] == ['downward', 'forward', 'left']
    # out of the right arm's reach: every right-arm grasp fails, then the left arm takes it
    assert values(session, 'picked')[-1][0] == 'LEFT'


def test_exercise_2_uses_the_arm_on_the_bottles_side(run_exercise):
    # the exercise 2 bottle stands to the robot's right
    assert values(run_exercise(2), 'picked')[-1][0] == 'RIGHT'


def test_exercise_3_uses_the_arm_on_the_bottles_side(run_exercise):
    # the exercise 3 bottle stands to the robot's left
    assert values(run_exercise(3), 'picked')[-1][0] == 'LEFT'


def test_exercise_4_grasps_from_the_top(run_exercise):
    assert values(run_exercise(4), 'picked') == [('RIGHT', 'FRONT', 'TOP')]
