"""Plans: sequences, failure handling with the next solution, monitors."""

import math
import threading

import pytest

from pycram.datastructures.enums import TaskStatus
from pycram.fluent import Fluent
from pycram.process_module import simulated_robot

from module11_pycram import plans, process_modules
from module11_pycram.action_designators import PickAction, brick_pose
from module11_pycram.robot import spawn_brick
from module11_pycram.robot_control import PoseUnreachable

FAR = brick_pose(0.0, 0.4)                    # 400 mm away: out of reach
NEAR = brick_pose(0.06, 0.175, theta=math.pi / 2)


def test_next_solution_after_a_failure(world):
    _, robot = world
    brick = spawn_brick(0.06, 0.175, theta=math.pi / 2)
    plan = PickAction.description([FAR, NEAR])
    with simulated_robot:
        plans.perform_next_solution(plan, failure_type=PoseUnreachable)
    assert list(robot.attachments) == [brick]
    # one failed try and one that succeeded; the order of PyCRAM's nodes means nothing
    statuses = [node.status for node in plan.nodes if repr(node) == '<Resolved PickAction>']
    assert len(statuses) == 2 and set(statuses) == {TaskStatus.FAILED, TaskStatus.SUCCEEDED}


def test_no_solution_left(world):
    with simulated_robot, pytest.raises(plans.NoSolutionLeft) as error:
        plans.perform_next_solution(PickAction.description([FAR, brick_pose(0.3, 0.3)]))
    assert isinstance(error.value.__cause__, PoseUnreachable)


def test_without_failure_handling_the_failure_ends_the_plan(world):
    with simulated_robot, pytest.raises(PoseUnreachable):
        PickAction.description([FAR, NEAR]).perform()


def test_sequence_and_shuttle(world):
    a, b = brick_pose(-0.06, 0.175, theta=math.pi / 2), NEAR
    brick = spawn_brick(-0.06, 0.175, theta=math.pi / 2)
    with simulated_robot:
        plans.pick_and_place_plan(a, b).perform()
    assert brick.get_position().x == pytest.approx(0.06)
    with simulated_robot:
        plans.shuttle_plan(b, a, times=2).perform()
    assert brick.get_position().x == pytest.approx(0.06)     # there and back, twice


def test_monitor_interrupts_the_demo(world, capsys):
    stop = Fluent(None)
    plan = plans.interruptible_demo(stop)
    motions = []
    original = process_modules.AL5DNavigation._execute

    def counting(self, motion):
        motions.append(motion)
        if len(motions) == 20:
            stop.set_value(True)
            threading.Event().wait(0.5)      # the monitor checks every 0.1 s
        return original(self, motion)

    process_modules.AL5DNavigation._execute = counting
    try:
        with simulated_robot:
            plan.perform()
    finally:
        process_modules.AL5DNavigation._execute = original
    assert plan.root.status == TaskStatus.INTERRUPTED or len(motions) < 100
    assert 20 <= len(motions) < 100           # the full demo has 178 motions
    plans.print_plan(plan)
    assert 'MonitorNode' in capsys.readouterr().out
