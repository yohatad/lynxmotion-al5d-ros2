"""Unit tests that need no ROS: grounding rules, fluents, pursue and the angle maths."""

import math
import threading
import time
from types import SimpleNamespace

from cram_my_beginner_tutorial.fluent import Fluent
from cram_my_beginner_tutorial.motion_designators import (
    a_motion, DesignatorError, PenMotion, reference, TurtleMotion)
from cram_my_beginner_tutorial.simple_plans import pursue, relative_angle_to
import pytest


# --- grounding: same rule order as the Lisp fact groups ---------------------------------------

def test_driving_with_speed_and_angle():
    assert reference(a_motion(type='driving', speed=1.0, angle=0.5)) == \
        ('drive', TurtleMotion(1.0, 0.5))


def test_driving_with_speed_only_and_angle_only():
    assert reference(a_motion(type='driving', speed=2.0)) == ('drive', TurtleMotion(2.0, 0.0))
    assert reference(a_motion(type='driving', angle=-1.0)) == ('drive', TurtleMotion(0.0, -1.0))


def test_moving_grounds_to_a_3d_goal():
    assert reference(a_motion(type='moving', goal=(2, 3))) == ('move', (2.0, 3.0, 0.0))


def test_pen_rules():
    full = a_motion(type='setting-pen', r=1, g=2, b=3, width=4, off=1)
    assert reference(full) == ('set-pen', PenMotion(1, 2, 3, 4, 1))
    colour = a_motion(type='setting-pen', r=1, g=2, b=3, width=4)
    assert reference(colour) == ('set-pen', PenMotion(1, 2, 3, 4, 0))
    off = a_motion(type='setting-pen', off=1)
    assert reference(off) == ('set-pen', PenMotion(255, 255, 255, 1, 1))


def test_unknown_designator_is_an_error():
    with pytest.raises(DesignatorError):
        reference(a_motion(type='flying'))


def test_designator_prints_like_lisp():
    assert str(a_motion(type='driving', speed=1)) == '(a motion (type driving) (speed 1))'


# --- fluents -----------------------------------------------------------------------------------

def test_derived_fluent_follows_its_parent():
    pose = Fluent()
    far = pose.derive(lambda x: x > 5)
    assert far.value is None
    pose.set(3)
    assert far.value is False
    pose.set(7)
    assert far.value is True
    pose.release(far)
    pose.set(1)
    assert far.value is True   # no longer updated


def test_wait_for_wakes_up_on_change():
    flag = Fluent()
    threading.Timer(0.1, flag.set, args=(True,)).start()
    started = time.monotonic()
    assert flag.wait_for(timeout=5.0) is True
    assert time.monotonic() - started < 2.0


def test_wait_for_times_out():
    assert Fluent(False).wait_for(timeout=0.1) is None


# --- pursue ------------------------------------------------------------------------------------

def test_pursue_returns_the_first_result_and_stops_the_others():
    stopped = []

    def quick(stop):
        return 'quick'

    def endless(stop):
        while not stop.is_set():
            stop.wait(0.01)
        stopped.append(True)
        return 'endless'

    assert pursue(endless, quick) == 'quick'
    assert stopped == [True]


# --- geometry ----------------------------------------------------------------------------------

@pytest.mark.parametrize('theta, goal, expected', [
    (0.0, (2.0, 1.0), 0.0),
    (0.0, (1.0, 2.0), math.pi / 2),
    (math.pi / 2, (2.0, 1.0), -math.pi / 2),
    (math.pi, (0.0, 1.0), 0.0),
])
def test_relative_angle_to(theta, goal, expected):
    pose = SimpleNamespace(x=1.0, y=1.0, theta=theta)
    assert relative_angle_to(goal + (0.0,), pose) == pytest.approx(expected, abs=1e-9)
