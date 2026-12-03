"""The four exercises in the world model, and the recovery steps on their own.

Each exercise runs as its own program (``python -m pr2_pick_place_pycram N``), as one would run
it: after a whole exercise in a world model (grasp, carry, release), PyCRAM no longer detects
objects in that world model. The recovery tests share one world model.
"""

import re
import subprocess
import sys

import pytest

from pycram.datastructures.enums import Arms
from pycram.process_module import simulated_robot

from pr2_pick_place_pycram import plans, poses
from pr2_pick_place_pycram.world import base_pose, make_world, spawn_bottle

ISLAND = poses.FINAL_OBJECT_DESTINATION[0]
SINK = poses.SINK_DESTINATION[0]
#: In another room: the bottle exists, but no look from the dining table sees it
OUT_OF_SIGHT = ((10.0, 10.0, 0.0), (0.0, 0.0, 0.0, 1.0))


@pytest.fixture(scope='session')
def world_and_robot():
    world, robot = make_world()
    yield world, robot
    world.exit()


_used = []


def spawn(pose):
    """A bottle with a name of its own (``bottle0``, ``bottle1``, ...)."""
    _used.append(spawn_bottle(pose, name=f'bottle{len(_used)}'))
    return _used[-1]


@pytest.fixture
def robot(world_and_robot, monkeypatch):
    world, robot = world_and_robot
    robot.detach_all()
    # earlier bottles go to another room: removing objects from the world model breaks
    # PyCRAM's perception for the objects added after them
    for i, bottle in enumerate(_used):
        bottle.set_pose(base_pose(20.0 + i, 20.0, 0.0))
    monkeypatch.setattr(plans, 'spawn_bottle', spawn)
    robot.set_pose(base_pose(*poses.BASE_POSE_NEAR_TABLE))
    with simulated_robot:
        plans.park_arms()
    return robot


@pytest.mark.parametrize('number, arm, destination, message', [
    # far left, out of the right arm's reach: the right arm fails, the left one takes it
    (1, 'left', ISLAND, 'Manipulation failed with the right arm'),
    (2, 'right', ISLAND, 'with the right arm'),         # on the right: the right arm
    (3, 'left', ISLAND, 'with the left arm'),           # on the left: the left arm
    (4, 'right', SINK, 'front grasp'),                  # from the top, into the sink
])
def test_exercise(number, arm, destination, message):
    result = subprocess.run([sys.executable, '-m', 'pr2_pick_place_pycram', str(number)],
                            capture_output=True, text=True, timeout=600)
    assert result.returncode == 0, result.stderr[-2000:]
    found = re.search(r'The bottle is at \(([-\d.]+), ([-\d.]+), ([-\d.]+)\), placed with the '
                      r'(\w+) arm', result.stdout)
    assert found, result.stdout[-2000:]
    position = tuple(float(value) for value in found.groups()[:3])
    assert position == pytest.approx(destination, abs=0.01)
    assert found.group(4) == arm
    assert message in result.stdout


def test_nowhere_to_be_found(robot, capsys):
    spawn(OUT_OF_SIGHT)
    with simulated_robot, pytest.raises(plans.ObjectNowhereToBeFound):
        plans.go_near_table_torso_up_and_park()
        plans.find_from_base_poses(robot, plans.find_object)
    output = capsys.readouterr().out
    assert output.count('Turning head') == 6          # two turns from each of three base poses
    assert 'Exhausted all the locations' in output


def test_torso_heights_are_tried(robot, capsys):
    spawn(OUT_OF_SIGHT)
    with simulated_robot, pytest.raises(plans.ObjectNowhereToBeFound):
        plans.find_object2(robot)
    assert capsys.readouterr().out.count('Changing torso link position') == 2


def test_preferred_arm(robot):
    left = spawn(poses.EXERCISE_BOTTLE_POSES[3])
    right = spawn(poses.EXERCISE_BOTTLE_POSES[2])
    assert plans.get_preferred_arm(robot, left) == Arms.LEFT
    assert plans.get_preferred_arm(robot, right) == Arms.RIGHT
