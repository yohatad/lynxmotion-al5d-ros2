"""Action designators of the AL5D and their plans (action-designators.lisp and high-level-plans.lisp).

An action designator describes a task (*pick the brick at this pose*). Its ``plan()`` says how,
in terms of motions and other actions, exactly as the Lisp functions ``pick``, ``place``, ...
did with ``exe:perform``. Every action has a ``description()``: the designator you put in a plan.
A description may list several values for a parameter; PyCRAM then tries them in order when the
plan asks for the next solution (see :mod:`plans`).

=============================================================  ==============================
Lisp                                                           Python
=============================================================  ==============================
``(an action (type approaching) (at ?target))``                ``ApproachAction.description(target)``
``(an action (type picking) (from ?pose))``                    ``PickAction.description(pose)``
``(an action (type placing) (to ?pose))``                      ``PlaceAction.description(pose)``
``(an action (type picking-and-placing) (from ?a) (to ?b))``   ``PickAndPlaceAction.description(a, b)``
``(an action (type transporting) (from ?a) (to ?b))``          ``TransportAction.description(a, b)``
``(an action (type parking))``                                 ``ParkAction.description()``
``(an action (type demoing))``                                 ``DemoAction.description()``
``(go-home)``                                                  ``GoHomeAction.description()``
``(defun pick (?destination) ...)``                            ``PickAction.plan()``
=============================================================  ==============================

Poses of bricks are given by :func:`brick_pose`: the position of the brick on the table and its
orientation about z; the gripper grasps it from above, turned like the brick.
"""

import math
import time
from dataclasses import dataclass

from typing_extensions import Iterable, Type, Union

from pycram.datastructures.partial_designator import PartialDesignator
from pycram.failures import PlanFailure
from pycram.datastructures.pose import PoseStamped
from pycram.has_parameters import has_parameters
from pycram.plan import with_plan
from pycram.robot_plans.actions.base import ActionDescription
from pycram.tf_transformations import quaternion_from_euler

from module11_pycram.location_designators import STEPS, DemoLocation
from module11_pycram.motion_designators import GraspingMotion, MovingMotion
from module11_pycram.robot import END_EFFECTOR_LENGTH, HOME
from module11_pycram.robot_control import pitch_and_yaw, wrist_pose

#: Gripper opening (m) to approach a brick, and to hold one (a brick is 15.8 mm wide)
GRIPPER_OPEN = 0.030
GRIPPER_CLOSED = 0.015
#: Height above the grasp pose from which the gripper approaches and to which it lifts (m)
APPROACH_DISTANCE = 0.020
#: Height above the table at which the gripper holds a brick (m): its fingertips are then 2.5 mm
#: above the table
GRASP_Z = 0.001
#: Joint1 of the parked arm (rad): turned to the side, so that the overhead camera sees the table
PARK_BASE = math.radians(80)
#: Height above the table of the fingertips while a brick is carried to another place (m): above a
#: stack of five bricks, so the arm passes over the bricks between the two places
TRANSIT_HEIGHT = 0.060


def brick_pose(x, y, z=0.0, theta=0.0):
    """Pose of a brick on the table: position (m) and orientation ``theta`` about z (rad)."""
    return PoseStamped.from_list([x, y, z], list(quaternion_from_euler(0.0, 0.0, theta)))


def grasp_pose(brick):
    """Wrist pose that holds ``brick`` (a :func:`brick_pose`): above it, gripper down, turned like it."""
    _, theta = pitch_and_yaw(brick)
    p = brick.position
    return wrist_pose(p.x, p.y, p.z + END_EFFECTOR_LENGTH + GRASP_Z, math.pi, theta)


def above(pose, distance):
    """``pose`` moved up by ``distance`` metres."""
    p, o = pose.position, pose.orientation
    return PoseStamped.from_list([p.x, p.y, p.z + distance], [o.x, o.y, o.z, o.w])


def transit_pose(pose):
    """Wrist pose over the brick pose ``pose`` from which the gripper goes down to it or that it
    lifts to: :data:`TRANSIT_HEIGHT` above the table, at least twice the approach above ``pose``."""
    return above(grasp_pose(pose), max(TRANSIT_HEIGHT - pose.position.z, 2 * APPROACH_DISTANCE))


def transport_poses(source, destination):
    """Every wrist pose of :class:`TransportAction` from ``source`` to ``destination``, in order:
    to check before a transport that the arm reaches them all."""
    poses = []
    for pose in (source, destination):
        goal = grasp_pose(pose)
        poses += [transit_pose(pose), above(goal, APPROACH_DISTANCE), goal]
    return poses


class GraspFailed(PlanFailure):
    """The gripper closed on nothing: the brick was not where the plan thought."""


class BrickSlipped(PlanFailure):
    """The brick was in the gripper after the lift, but not any more over the destination."""


class BrickMisplaced(PlanFailure):
    """After a place the brick is not where the plan put it (it slid, bounced or fell off)."""


class TowerFell(PlanFailure):
    """The stack a brick was put on is not there any more: the plan must be made anew."""


class GaveUp(PlanFailure):
    """A transport failed every time it was tried."""


def gripper_turn(pose):
    """0 or pi (rad): how the gripper that holds the brick at ``pose`` (a :func:`brick_pose`) is
    turned from the brick's yaw. The wrist turns only 90 degrees each way, so for some yaws and
    places the gripper holds the brick the other way round; a brick held off its centre then has
    to be put down with the offset the other way too."""
    from module11_pycram.robot_control import compute_joint_angles
    joints = compute_joint_angles(grasp_pose(pose))
    _, yaw = pitch_and_yaw(pose)
    heading = joints[4] - joints[0] + math.pi / 2       # the gripper's yaw on the table
    return abs(math.remainder(heading - yaw, 2 * math.pi))


def park_pose():
    """Wrist pose of the parked arm: the home position turned by :data:`PARK_BASE`, out of the
    overhead camera's view (it looks at the table from 25 cm up, the arm is then 22 cm up at the
    side)."""
    from module11_pycram.kinematics import forward_kinematics
    x, y, z = (value / 1000.0 for value in forward_kinematics((PARK_BASE, HOME[1], HOME[2])))
    return wrist_pose(x, y, z, math.pi / 2, math.pi / 2)


class _Action(ActionDescription):
    """Actions of this tutorial check nothing before and after their plan."""

    def validate_precondition(self):
        pass

    def validate_postcondition(self, result=None):
        pass


@has_parameters
@dataclass
class ApproachAction(_Action):
    """Move the wrist :data:`APPROACH_DISTANCE` above ``target``, keeping its orientation."""

    target: PoseStamped

    def plan(self):
        return MovingMotion(above(self.target, APPROACH_DISTANCE)).perform()

    @classmethod
    @with_plan
    def description(cls, target: Union[Iterable[PoseStamped], PoseStamped]
                    ) -> PartialDesignator[Type['ApproachAction']]:
        return PartialDesignator(ApproachAction, target=target)


@has_parameters
@dataclass
class PickAction(_Action):
    """Open, approach, go down, close, lift: pick the brick at ``source`` (a :func:`brick_pose`)."""

    source: PoseStamped

    def plan(self):
        goal = grasp_pose(self.source)
        GraspingMotion(GRIPPER_OPEN).perform()
        ApproachAction.description(goal).perform()
        MovingMotion(goal).perform()
        GraspingMotion(GRIPPER_CLOSED).perform()
        ApproachAction.description(goal).perform()

    @classmethod
    @with_plan
    def description(cls, source: Union[Iterable[PoseStamped], PoseStamped]
                    ) -> PartialDesignator[Type['PickAction']]:
        return PartialDesignator(PickAction, source=source)


@has_parameters
@dataclass
class PlaceAction(_Action):
    """Approach, go down, open, lift, close: put the held brick at ``destination``."""

    destination: PoseStamped

    def plan(self):
        goal = grasp_pose(self.destination)
        ApproachAction.description(goal).perform()
        MovingMotion(goal).perform()
        GraspingMotion(GRIPPER_OPEN).perform()
        ApproachAction.description(goal).perform()
        GraspingMotion(GRIPPER_CLOSED).perform()

    @classmethod
    @with_plan
    def description(cls, destination: Union[Iterable[PoseStamped], PoseStamped]
                    ) -> PartialDesignator[Type['PlaceAction']]:
        return PartialDesignator(PlaceAction, destination=destination)


@has_parameters
@dataclass
class PickAndPlaceAction(_Action):
    """Pick the brick at ``source`` and place it at ``destination``."""

    source: PoseStamped
    destination: PoseStamped

    def plan(self):
        PickAction.description(self.source).perform()
        PlaceAction.description(self.destination).perform()

    @classmethod
    @with_plan
    def description(cls, source: Union[Iterable[PoseStamped], PoseStamped],
                    destination: Union[Iterable[PoseStamped], PoseStamped]
                    ) -> PartialDesignator[Type['PickAndPlaceAction']]:
        return PartialDesignator(PickAndPlaceAction, source=source, destination=destination)


@has_parameters
@dataclass
class TransportAction(_Action):
    """Carry the brick at ``source`` to ``destination``, passing high above the other bricks.

    A pick and place with the way in between: the gripper comes down to the brick from
    :func:`transit_pose`, lifts it back up there, moves over the destination at that height and
    goes down to place it. :class:`PickAndPlaceAction` moves from one brick to the other 2 cm
    above them and can sweep through a stack standing in between.

    It checks by feel that it holds the brick (:func:`~module11_pycram.process_modules.holding_brick`):
    after the lift (else :class:`GraspFailed`) and over the destination (else :class:`BrickSlipped`).
    """

    source: PoseStamped
    destination: PoseStamped

    def plan(self):
        from module11_pycram.process_modules import holding_brick
        MovingMotion(transit_pose(self.source)).perform()
        PickAction.description(self.source).perform()
        if not holding_brick():
            raise GraspFailed(f'nothing in the gripper after the grasp at {_where(self.source)}')
        MovingMotion(transit_pose(self.source)).perform()
        MovingMotion(transit_pose(self.destination)).perform()
        if not holding_brick():
            raise BrickSlipped('the brick slipped out of the gripper on the way')
        PlaceAction.description(self.destination).perform()
        MovingMotion(transit_pose(self.destination)).perform()

    @classmethod
    @with_plan
    def description(cls, source: Union[Iterable[PoseStamped], PoseStamped],
                    destination: Union[Iterable[PoseStamped], PoseStamped]
                    ) -> PartialDesignator[Type['TransportAction']]:
        return PartialDesignator(TransportAction, source=source, destination=destination)


@has_parameters
@dataclass
class ParkAction(_Action):
    """Turn the arm to the side, out of the overhead camera's view, to look at the table."""

    def plan(self):
        MovingMotion(park_pose()).perform()

    @classmethod
    @with_plan
    def description(cls) -> PartialDesignator[Type['ParkAction']]:
        return PartialDesignator(ParkAction)


def _where(pose):
    p = pose.position
    return f'({p.x * 1000:.0f}, {p.y * 1000:.0f}) mm'


@has_parameters
@dataclass
class GoHomeAction(_Action):
    """Arm to its home position, gripper fully open (``go-home`` in Lisp)."""

    def plan(self):
        from module11_pycram.robot import GRIPPER_MAX
        from module11_pycram.kinematics import forward_kinematics
        # the home position as a wrist pose: upper arm up, forearm and gripper pointing forward
        # (pitch 90 deg), the gripper not rolled (yaw 90 deg gives Joint5 = 0)
        x, y, z = (value / 1000.0 for value in forward_kinematics(HOME[:3]))
        MovingMotion(wrist_pose(x, y, z, math.pi / 2, math.pi / 2)).perform()
        GraspingMotion(GRIPPER_MAX).perform()

    @classmethod
    @with_plan
    def description(cls) -> PartialDesignator[Type['GoHomeAction']]:
        return PartialDesignator(GoHomeAction)


@has_parameters
@dataclass
class DemoAction(_Action):
    """The demo of the Lisp tutorial: home, the 13 steps of :class:`DemoLocation`, home.

    ``pause`` (s) is waited after each step, as ``(sleep 3)`` in Lisp; 0 in the world model.
    """

    pause: float = 0.0

    def plan(self):
        GoHomeAction.description().perform()
        for step in range(1, STEPS + 1):
            for pose in DemoLocation(step_no=step):     # every solution of the designator
                MovingMotion(pose).perform()
            time.sleep(self.pause)
            if step + 1 in (5, 7, 9, 12):
                GraspingMotion(GRIPPER_OPEN).perform()
            if step + 1 in (2, 8):
                GraspingMotion(GRIPPER_CLOSED).perform()
        GoHomeAction.description().perform()

    @classmethod
    @with_plan
    def description(cls, pause: Union[Iterable[float], float] = 0.0
                    ) -> PartialDesignator[Type['DemoAction']]:
        return PartialDesignator(DemoAction, pause=pause)
