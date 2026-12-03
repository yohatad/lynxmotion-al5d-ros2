"""Plans of the turtle (simple-plans.lisp of the Lisp tutorial, and the plan language).

``move_to`` is the plan of the Lisp tutorial: turn until the turtle faces the goal, drive
straight, and stop as soon as a fluent says the goal is reached. In Lisp ``pursue`` ran the
driving loop and ``(wait-for reached)`` side by side; here the loop waits on the fluent for
0.1 s between commands, which is the same ``(wait-duration 0.1)`` and ``wait-for`` in one.

The other plans use PyCRAM's plan language: a square as a sequence of motions, and circles that
a ``MonitorPlan`` stops when a fluent becomes true.

=====================================================  ======================================
Lisp                                                   Python
=====================================================  ======================================
``(defun move-to (?goal) (pursue (wait-for ...) ...))``  ``move_to(turtle, goal)``
``(fl< (fl-funcall #'distance ...) threshold)``        ``reached_fluent(turtle, goal)``
``(seq (perform a) (perform b))``                      ``SequentialPlan(a, b)``
``(pursue (wait-for fluent) (loop (perform ...)))``    ``MonitorPlan(fluent, RepeatPlan(n, ...))``
=====================================================  ======================================
"""

import math
import time

from pycram.fluent import Fluent
from pycram.language import MonitorPlan, RepeatPlan, SequentialPlan

from cram_beginner_tutorial_pycram.motion_designators import (DrivingMotion, MovingMotion,
                                                             SettingPenMotion)


class GoalNotReached(Exception):
    """The turtle did not reach the goal in time."""


def relative_angle_to(goal, pose):
    """Angle (rad) by which a turtle at ``pose`` must turn to face ``goal`` = (x, y)."""
    dx, dy = goal[0] - pose.x, goal[1] - pose.y
    x = math.cos(pose.theta) * dx + math.sin(pose.theta) * dy
    y = -math.sin(pose.theta) * dx + math.cos(pose.theta) * dy
    return math.atan2(y, x)


def reached_fluent(turtle, goal, distance_threshold=0.1):
    """A fluent that is True once the turtle is within ``distance_threshold`` of ``goal``.

    PyCRAM's convention: the value is True or None, so ``wait_for`` blocks until True. As a child
    of the pose fluent it is re-evaluated on every pose message (62.5 Hz).
    """
    reached = Fluent(lambda: True if turtle.distance_to(goal) < distance_threshold else None,
                     name='reached')
    turtle.pose.add_child(reached)
    return reached


def move_to(turtle, goal, distance_threshold=0.1, timeout=60.0, speed=3.0,
            heading_tolerance=1e-5, ang_vel_factor=4.0):
    """Send velocity commands until the turtle is within ``distance_threshold`` of ``goal``.

    :raises GoalNotReached: when ``timeout`` seconds pass first.
    """
    reached = reached_fluent(turtle, goal, distance_threshold)
    deadline = time.monotonic() + timeout
    try:
        while not reached.get_value():
            if time.monotonic() > deadline:
                raise GoalNotReached(f'{goal} not reached within {timeout} s')
            pose = turtle.pose.get_value()
            if pose is not None:
                angle = relative_angle_to(goal, pose)
                if abs(angle) > heading_tolerance:      # turn first, then go straight
                    turtle.send_vel_cmd(0.0, ang_vel_factor * angle)
                else:
                    turtle.send_vel_cmd(speed, 0.0)
            reached.wait_for(0.1)                       # (wait-duration 0.1), or reached
    finally:                                            # unwind-protect: stop the turtle
        turtle.send_vel_cmd(0.0, 0.0)
        turtle.pose._children.remove(reached)           # Fluent has no public way to do this
    return True


def square_plan(size=2.0, x=5.5, y=5.5, colour=(255, 0, 0)):
    """Draw a square with the lower left corner at (x, y): pen on, four moves."""
    corners = [(x + size, y), (x + size, y + size), (x, y + size), (x, y)]
    return SequentialPlan(SettingPenMotion(*colour, width=3, off=0),
                          *[MovingMotion(corner) for corner in corners])


def circles_until(stop, speed=1.0, angle=1.0, rounds=100):
    """Drive in circles until the fluent ``stop`` becomes true (or ``rounds`` commands).

    The monitor checks ``stop`` every 0.1 s. Motions in the world model take no time, so give
    them some (``ProcessModule.execution_delay``) or all of them are done before it notices.
    """
    if not isinstance(stop, Fluent):
        stop = Fluent(stop)
    return MonitorPlan(stop, RepeatPlan(rounds, DrivingMotion(speed, angle)))
