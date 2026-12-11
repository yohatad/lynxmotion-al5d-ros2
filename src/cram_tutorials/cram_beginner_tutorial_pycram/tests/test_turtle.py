"""The turtle's designators and plans, in the world model and on turtlesim."""

import math

import pytest

from pycram.datastructures.enums import TaskStatus
from pycram.process_module import real_robot, simulated_robot

from cram_beginner_tutorial_pycram import simple_plans
from cram_beginner_tutorial_pycram.motion_designators import (DrivingMotion, MovingMotion,
                                                             SettingPenMotion)
from cram_beginner_tutorial_pycram.process_modules import TurtlesimPenControl, turtle_pose_in_world


def test_motion_defaults_fill_what_the_rules_left_open():
    # (a motion (type driving) (speed 1)): the angle is 0, as the second Lisp rule intended
    assert DrivingMotion(1.0).root.designator_ref.angle == 0.0
    pen = SettingPenMotion(off=1).root.designator_ref
    assert (pen.r, pen.g, pen.b, pen.width, pen.off) == (255, 255, 255, 1, 1)


def test_relative_angle():
    class Pose:
        x, y, theta = 0.0, 0.0, math.pi / 2
    assert simple_plans.relative_angle_to((1.0, 0.0), Pose) == pytest.approx(-math.pi / 2)


# --- the world model -------------------------------------------------------------------------

def test_drive_in_the_world_model(world):
    with simulated_robot:
        DrivingMotion(1.0, 0.0).perform()
    x, y, theta = turtle_pose_in_world()
    assert (x, y) == pytest.approx((6.544, 5.544), abs=1e-3)
    with simulated_robot:
        DrivingMotion(0.0, math.pi / 2).perform()
    assert turtle_pose_in_world()[2] == pytest.approx(math.pi / 2, abs=1e-3)


def test_square_in_the_world_model(world):
    plan = simple_plans.square_plan(2.0)
    with simulated_robot:
        plan.perform()
    assert turtle_pose_in_world()[:2] == pytest.approx((5.5, 5.5), abs=1e-3)
    assert TurtlesimPenControl.pen == (255, 0, 0, 3, 0)
    assert plan.root.status == TaskStatus.SUCCEEDED


def test_monitor_stops_the_circles(world):
    def outside():
        x, _, _ = turtle_pose_in_world()
        return True if x > 7.0 else None
    from datetime import timedelta
    from pycram.process_module import ProcessModule
    plan = simple_plans.circles_until(outside, speed=0.5, angle=0.0, rounds=20)
    # motions in the world model take no time: without a delay the 20 commands are done before
    # the monitor, which checks its fluent every 0.1 s, has a chance to stop them
    ProcessModule.execution_delay = timedelta(seconds=0.2)
    try:
        with simulated_robot:
            plan.perform()
    finally:
        ProcessModule.execution_delay = timedelta(seconds=0)
    # 0.5 m per command from x = 5.544: past 7.0 after 3 commands, plus the up to 0.1 s the
    # monitor takes to notice; far from the 20 commands of the repeat
    assert 7.0 < turtle_pose_in_world()[0] < 9.0


# --- turtlesim -------------------------------------------------------------------------------

def test_move_on_turtlesim(world, turtlesim):
    with real_robot:
        MovingMotion((8.0, 8.0)).perform()
    assert turtlesim.distance_to((8.0, 8.0)) < 0.1


def test_pen_and_drive_on_turtlesim(world, turtlesim):
    before = turtlesim.pose.get_value()
    with real_robot:
        assert SettingPenMotion(255, 0, 0, 3, 0).perform() is not False
        DrivingMotion(1.0, 0.0).perform()
    import time
    time.sleep(1.5)                              # turtlesim drives for one second
    after = turtlesim.pose.get_value()
    assert math.hypot(after.x - before.x, after.y - before.y) == pytest.approx(1.0, abs=0.2)
