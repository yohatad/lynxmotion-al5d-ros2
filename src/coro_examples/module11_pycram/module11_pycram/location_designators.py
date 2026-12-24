"""Location designators of the AL5D demo (location-designators.lisp of the Lisp tutorial).

A location designator describes *where* (``(a location (type location) (step-no 3))``) and is
resolved to poses only when the plan needs them. A description can have many solutions: in
Lisp ``reference`` gave the first and ``next-solution`` the following ones; in PyCRAM
``ground()`` gives the first and iterating over the designator gives all of them.

The demo moves the gripper through 13 steps: show the gripper pointing up and sideways, go down
to a brick, pick it up, slide it along x, drop it in a tray and do it all again.

=======================================================  =====================================
Lisp                                                     Python
=======================================================  =====================================
``(a location (type location) (step-no ?i))``            ``DemoLocation(step_no=i)``
``(reference designator)``                               ``designator.ground()``
``(loop for x = goal then (next-solution x) while x)``   ``for pose in designator:``
``(register-location-generator 5 robot-...-generator)``  (the class itself is the generator)
``(a location (on table) (free t))``                     ``FreeLocation(occupied)``
=======================================================  =====================================
"""

import math

from pycram.designator import LocationDesignatorDescription

from module11_pycram.robot import END_EFFECTOR_LENGTH
from module11_pycram.robot_control import wrist_pose

#: The brick of the demo: position (m) and orientation (rad) on the table
OBJECT = (0.0, 0.187, 0.0)
OBJECT_THETA = math.pi / 2
#: Where the gripper is shown off: the wrist above the base, at shoulder height plus the upper arm
EXAMPLE = (0.0, 0.187, 0.220)
#: Wrist height of the slide along x. The Lisp demo slid at 0.216 m, where a gripper pointing
#: straight down needs Joint4 = -90.5 to -91 degrees, just past its limit: the Lisp inverse
#: kinematics did not check the limits and the arm stopped at them. Up to 0.216 m the whole
#: slide is within the limits.
SLIDE_Z = 0.210
#: How far the brick is slid along x, and the tray it is dropped into
SIDE_X = 0.100
TRAY = (0.150, 0.100, 0.090)
#: Approach from 5 cm above the brick in steps of 2 mm
APPROACH = 0.050
DELTA = 0.002
STEPS = 13


def _down(x, y, z, yaw=math.pi / 2):
    """Gripper pointing down with its grasp point at (x, y, z): the wrist is above it."""
    return wrist_pose(x, y, z + END_EFFECTOR_LENGTH, math.pi, yaw)


def _above_object(height):
    """Gripper pointing down, ``height`` above the brick, turned like the brick."""
    x, y, z = OBJECT
    return _down(x, y, z + height, OBJECT_THETA)


def _range(start, stop, step):
    """``start, start + step, ... stop`` (both ends included), without float drift."""
    count = round(abs(stop - start) / abs(step))
    return [start + i * math.copysign(abs(step), stop - start) for i in range(count + 1)]


class DemoLocation(LocationDesignatorDescription):
    """The wrist poses of one step (1 to 13) of the demo."""

    def __init__(self, step_no):
        super().__init__()
        if not 1 <= step_no <= STEPS:
            raise ValueError(f'step_no must be between 1 and {STEPS}, not {step_no}')
        self.step_no = step_no

    def ground(self):
        """The first pose of the step (``reference`` in Lisp)."""
        return next(iter(self))

    def __iter__(self):
        ex, ey, ez = EXAMPLE
        step = self.step_no
        if step == 1:       # gripper up, turned twice; sideways; sideways and low; above the brick
            yield wrist_pose(ex, ey, ez, 0.0, 0.0)
            yield wrist_pose(ex, ey, ez, 0.0, math.pi / 2)
            yield wrist_pose(ex, ey, ez, math.pi / 2, math.pi / 2)
            yield wrist_pose(ex, ey, ez, math.pi / 2, math.pi / 2)
            yield wrist_pose(ex, ey, 0.040, math.pi / 2, math.pi / 2)
            yield _above_object(APPROACH)
        elif step == 2:     # down to the brick
            for height in _range(APPROACH, 0.0, DELTA):
                yield _above_object(height)
        elif step == 3:     # back up
            for height in _range(0.0, APPROACH, DELTA):
                yield _above_object(height)
        elif step == 4:     # slide along x
            for x in _range(ex, ex + SIDE_X, DELTA):
                yield _down(x, ey, SLIDE_Z - END_EFFECTOR_LENGTH)
        elif step in (5, 12):   # over the tray
            yield _down(*TRAY)
        elif step == 6:     # slide back
            for x in _range(ex + SIDE_X, ex, DELTA):
                yield _down(x, ey, SLIDE_Z - END_EFFECTOR_LENGTH)
        elif step in (7, 9):    # above the brick
            yield _above_object(APPROACH)
        elif step == 8:     # at the brick
            yield _above_object(0.0)
        elif step in (10, 13):
            yield _down(ex, ey, SLIDE_Z - END_EFFECTOR_LENGTH)
        elif step == 11:
            yield _down(ex + SIDE_X, ey, SLIDE_Z - END_EFFECTOR_LENGTH)


class FreeLocation(LocationDesignatorDescription):
    """Places on the table where a brick fits: clear of the other bricks and within reach.

    The solutions are brick poses (bottom at z = 0) on a 2 cm grid in front of the arm, the one
    nearest to ``near`` first; the commands use it to put a brick down somewhere out of the way.

    :param occupied: (x, y) in metres of the bricks already on the table
    :param near: (x, y) in metres where a place is preferred
    :param clearance: least distance (m) between the centre of the place and of every brick
    :param theta: orientation of the brick about z (rad)
    :param reachable: a function telling whether the arm can put a brick at a pose; every place
        is taken when it is None
    """

    #: The part of the table that is searched (m): in front of the arm, where it can grasp
    X_RANGE = (-0.12, 0.12)
    Y_RANGE = (0.12, 0.24)
    GRID = 0.02

    def __init__(self, occupied, near=(0.0, 0.17), clearance=0.045, theta=math.pi / 2,
                 reachable=None):
        super().__init__()
        self.occupied = [tuple(xy) for xy in occupied]
        self.near = near
        self.clearance = clearance
        self.theta = theta
        self.reachable = reachable

    def ground(self):
        """The first free place (``reference`` in Lisp); StopIteration when there is none."""
        return next(iter(self))

    def __iter__(self):
        from pycram.datastructures.pose import PoseStamped
        from pycram.tf_transformations import quaternion_from_euler

        orientation = list(quaternion_from_euler(0.0, 0.0, self.theta))
        places = [(x, y) for x in _range(*self.X_RANGE, self.GRID) for y in _range(*self.Y_RANGE, self.GRID)]
        places.sort(key=lambda xy: math.hypot(xy[0] - self.near[0], xy[1] - self.near[1]))
        for x, y in places:
            if any(math.hypot(x - ox, y - oy) < self.clearance for ox, oy in self.occupied):
                continue
            pose = PoseStamped.from_list([x, y, 0.0], orientation)
            if self.reachable is None or self.reachable(pose):
                yield pose
