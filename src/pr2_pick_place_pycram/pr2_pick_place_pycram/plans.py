"""The plans of the four bottle exercises (move-bottle-exercise-1 to -4 of the Lisp tutorial).

The PR2 looks for a bottle on the dining table, picks it up and puts it on the kitchen island.
Each exercise adds a way to recover from a failure:

1. not seen: look left and right; still not seen: search from other base poses; then every grasp
   with the right arm, and the other arm if none works;
2. the arm on the bottle's side of the robot (``get_preferred_arm``);
3. the search also changes the torso height (``find_object2``);
4. look down, detect, pick from the top, put the bottle into the island's sink.

The actions are PyCRAM's own (navigate, look, detect, pick up, place, park, torso). The Lisp
``handle-failure`` blocks become ``try`` / ``except`` around them, the ``retry`` a loop.

======================================================  =====================================
Lisp                                                    Python
======================================================  =====================================
``(exe:perform (an action (type navigating) ...))``     ``NavigateActionDescription(pose).perform()``
``(handle-failure perception-object-not-found ...)``    ``except PerceptionObjectNotFound:``
``(cpl:retry)``                                          the next pass of a ``while`` loop
``(cpl:fail 'object-nowhere-to-be-found)``              ``raise ObjectNowhereToBeFound(...)``
======================================================  =====================================
"""

from pycram.datastructures.enums import (ApproachDirection, Arms, DetectionTechnique, TorsoState,
                                         VerticalAlignment)
from pycram.datastructures.grasp import GraspDescription
from pycram.datastructures.pose import PoseStamped
from pycram.designators.object_designator import BelieveObject
from pycram.failures import (IKError, ManipulationLowLevelFailure, ObjectNotGraspedError,
                             ObjectUnreachable, PerceptionObjectNotFound, PlanFailure)
from pycram.local_transformer import LocalTransformer
from pycram.process_module import simulated_robot
from pycram.robot_plans import (DetectActionDescription, LookAtActionDescription,
                                MoveTorsoActionDescription, NavigateActionDescription,
                                ParkArmsActionDescription, PickUpActionDescription,
                                PlaceActionDescription)

from pr2_pick_place_pycram import poses
from pr2_pick_place_pycram.world import Bottle, base_pose, make_world, spawn_bottle


class ObjectNowhereToBeFound(PlanFailure):
    """Every look direction (and torso height) failed (``object-nowhere-to-be-found``)."""


#: What may go wrong while grasping: no inverse kinematics, the arm cannot get there, nothing held
MANIPULATION_FAILURES = (IKError, ObjectUnreachable, ManipulationLowLevelFailure,
                         ObjectNotGraspedError)
#: The Lisp grasps ``:front :left-side :right-side :back``
GRASPS = (ApproachDirection.FRONT, ApproachDirection.LEFT, ApproachDirection.RIGHT,
          ApproachDirection.BACK)


def say(text):
    """The recovery messages of the Lisp version (``format t``)."""
    print(text, flush=True)


def other_arm(arm):
    return Arms.RIGHT if arm == Arms.LEFT else Arms.LEFT


# --- the robot's basic actions -----------------------------------------------------------------

def go(base, name=''):
    say(f'Navigating {name}'.rstrip())
    NavigateActionDescription(base_pose(*base)).perform()


def move_torso(state):
    MoveTorsoActionDescription(TorsoState[state]).perform()


def park_arms():
    ParkArmsActionDescription(Arms.BOTH).perform()


def look_at(target, robot):
    """Look at ``target`` = (x, y, z) in the robot's frame, as the Lisp look coordinates."""
    LookAtActionDescription(PoseStamped.from_list(list(target), frame=robot.tf_frame)).perform()


def detect(object_type=Bottle):
    """Detect an object of ``object_type`` in view, or raise ``PerceptionObjectNotFound``.

    Performed with ``resolve()``: a detection performed as a plan node returns None in this
    PyCRAM version (its motion is a sub-plan, and ``SubPlan.perform`` drops the result).
    """
    found = DetectActionDescription(DetectionTechnique.TYPES,
                                    object_designator=BelieveObject(types=[object_type])
                                    ).resolve().perform()
    if not found:
        raise PerceptionObjectNotFound(object_type, DetectionTechnique.TYPES, None)
    return found[0]


def go_near_table_torso_up_and_park():
    go(poses.BASE_POSE_NEAR_TABLE, 'near the table')
    move_torso(poses.TORSO_HEIGHT)
    park_arms()


# --- finding the bottle --------------------------------------------------------------------------

def find_object(robot, object_type=Bottle):
    """Look down, left and right in turn until the object is detected (``find-object``)."""
    directions = list(poses.LOOK_DIRECTIONS)
    look_at(directions.pop(0), robot)
    while True:
        try:
            return detect(object_type)
        except PerceptionObjectNotFound:
            if directions:
                say('Perception error happened! Turning head.')
                look_at(poses.FORWARD_LOOK_COORDINATE, robot)
                look_at(directions.pop(0), robot)
                continue
            look_at(poses.FORWARD_LOOK_COORDINATE, robot)
            raise ObjectNowhereToBeFound(object_type.__name__)


def find_object2(robot, object_type=Bottle):
    """``find_object`` that also changes the torso height when nothing is seen (``find-object2``)."""
    heights = list(poses.TORSO_ALTERNATIVES)
    move_torso(poses.TORSO_HEIGHT)
    while True:
        try:
            return find_object(robot, object_type)
        except ObjectNowhereToBeFound:
            if heights:
                say('Perception error happened! Changing torso link position')
                move_torso(heights.pop(0))
                continue
            say('All Torso link positions exhausted :(')
            raise


def find_from_base_poses(robot, finder=find_object, object_type=Bottle):
    """Run ``finder`` from the table, then from the two other base poses."""
    alternatives = [('near the table towards the island', poses.BASE_POSE_NEAR_TABLE_TOWARDS_ISLAND),
                    ('near the sink surface', poses.BASE_POSE_NEAR_SINK_SURFACE)]
    while True:
        try:
            return finder(robot, object_type)
        except ObjectNowhereToBeFound:
            if alternatives:
                say('Changing the base to a new location to try finding the object')
                name, base = alternatives.pop(0)
                go(base, name)
                continue
            say('Exhausted all the locations to search. Cannot find the object')
            raise


# --- choosing the arm and grasping ---------------------------------------------------------------

def get_preferred_arm(robot, obj):
    """The arm on the object's side of the robot (``get-preferred-arm``)."""
    in_robot = LocalTransformer().transform_pose(obj.pose, robot.tf_frame).position
    if in_robot.x > 0:                          # in front of the robot
        return Arms.LEFT if in_robot.y > 0 else Arms.RIGHT
    return Arms.RIGHT if in_robot.y > 0 else Arms.LEFT


def pick_up(obj, arm, approach=ApproachDirection.FRONT, vertical=VerticalAlignment.NoAlignment):
    say(f'Picking up with the {arm.name.lower()} arm, {approach.name.lower()} grasp')
    PickUpActionDescription(obj, arm, GraspDescription(approach, vertical, False)).perform()


def pick_up_object(robot, obj, arm):
    """Every grasp with ``arm``, then once more with the other arm (``pick-up-object``).

    :return: the arm that holds the object.
    """
    for current in (arm, other_arm(arm)):
        for grasp in GRASPS:
            try:
                pick_up(obj, current, grasp)
                return current
            except MANIPULATION_FAILURES:
                say(f'Grasping failed with {current.name.lower()} arm and {grasp.name.lower()} grasp')
                park_arms()
        say(f'Manipulation failed with the {current.name.lower()} arm')
    say('No more arm change retries left :(')
    raise ObjectUnreachable(obj.name)


def _yaw(orientation):
    from pycram.tf_transformations import euler_from_quaternion
    return euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])[2]


def facing_destination(robot, obj, arm, destination):
    """``destination`` turned about z so that the gripper points the way the robot faces.

    The bottle is round, so it can be set down turned. After a side grasp the gripper points
    sideways relative to the bottle; placed unturned, the arm would have to reach over the
    island sideways, which it cannot. While the bottle is held, the gripper's direction in the
    bottle's frame stays the same, so the bottle's yaw decides where the gripper points.
    """
    import math
    import numpy as np
    from pycram.robot_description import RobotDescription
    from pycram.tf_transformations import quaternion_from_euler, quaternion_matrix

    def rotation(orientation):
        return quaternion_matrix([orientation.x, orientation.y, orientation.z, orientation.w])[:3, :3]

    tool = RobotDescription.current_robot_description.get_arm_chain(arm).get_tool_frame()
    in_bottle = rotation(obj.pose.orientation).T @ rotation(robot.get_link_pose(tool).orientation) \
        @ np.array([1.0, 0.0, 0.0])                 # the gripper's x axis, in the bottle's frame
    yaw = _yaw(robot.pose.orientation) - math.atan2(in_bottle[1], in_bottle[0])
    (x, y, z), _ = destination
    return PoseStamped.from_list([x, y, z], list(quaternion_from_euler(0.0, 0.0, yaw)))


def deliver(robot, obj, arm, base=poses.BASE_POSE_NEAR_COUNTER,
            destination=poses.FINAL_OBJECT_DESTINATION, name='near the counter', turn=True):
    """Common end of every exercise: park, go, place, park.

    :param turn: turn the bottle so the gripper faces forward (side grasps); a top grasp keeps it
    """
    park_arms()
    go(base, name)
    if turn:
        target = facing_destination(robot, obj, arm, destination)
    else:
        (x, y, z), quaternion = destination
        target = PoseStamped.from_list([x, y, z], list(quaternion))
    PlaceActionDescription(obj, target, arm).perform()
    park_arms()


# --- the exercises ---------------------------------------------------------------------------------

def move_bottle_exercise_1(robot, bottle_pose=None):
    """Search from other base poses when the bottle is not found; right arm first."""
    bottle = spawn_bottle(bottle_pose or poses.EXERCISE_BOTTLE_POSES[1])
    go_near_table_torso_up_and_park()
    find_from_base_poses(robot, find_object)
    arm = pick_up_object(robot, bottle, Arms.RIGHT)
    deliver(robot, bottle, arm)
    return bottle, arm


def move_bottle_exercise_2(robot, bottle_pose=None):
    """As exercise 1, but the arm is chosen by the bottle's side."""
    bottle = spawn_bottle(bottle_pose or poses.EXERCISE_BOTTLE_POSES[2])
    go_near_table_torso_up_and_park()
    find_from_base_poses(robot, find_object)
    arm = pick_up_object(robot, bottle, get_preferred_arm(robot, bottle))
    deliver(robot, bottle, arm)
    return bottle, arm


def move_bottle_exercise_3(robot, bottle_pose=None):
    """As exercise 2, and the search also changes the torso height."""
    bottle = spawn_bottle(bottle_pose or poses.EXERCISE_BOTTLE_POSES[3])
    go_near_table_torso_up_and_park()
    find_from_base_poses(robot, find_object2)
    arm = pick_up_object(robot, bottle, get_preferred_arm(robot, bottle))
    deliver(robot, bottle, arm)
    return bottle, arm


def move_bottle_exercise_4(robot, bottle_pose=None):
    """Look down, detect, and pick the bottle from the top with the right arm; into the sink."""
    bottle = spawn_bottle(bottle_pose or poses.EXERCISE_BOTTLE_POSES[4])
    go_near_table_torso_up_and_park()
    look_at(poses.DOWNWARD_LOOK_COORDINATE, robot)
    detect()
    pick_up(bottle, Arms.RIGHT, ApproachDirection.FRONT, VerticalAlignment.TOP)
    deliver(robot, bottle, Arms.RIGHT, poses.BASE_POSE_NEAR_SINK, poses.SINK_DESTINATION,
            'near the sink', turn=False)
    return bottle, Arms.RIGHT


EXERCISES = {1: move_bottle_exercise_1, 2: move_bottle_exercise_2,
             3: move_bottle_exercise_3, 4: move_bottle_exercise_4}


def run_in(robot, number, bottle_pose=None):
    """Run one exercise in the world model of ``robot``; returns the bottle's position and the arm."""
    with simulated_robot:
        bottle, arm = EXERCISES[number](robot, bottle_pose)
    p = bottle.get_position()
    return (p.x, p.y, p.z), arm


def run(number, bottle_pose=None, gui=False):
    """Run one exercise in a new world model (one world per program)."""
    world, robot = make_world(gui=gui)
    try:
        return run_in(robot, number, bottle_pose)
    finally:
        world.exit()
