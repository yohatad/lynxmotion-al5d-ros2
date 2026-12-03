"""The four bottle exercises and their helpers (pick-and-place.lisp), on CoraPlex.

=================================================  ==================================================
Lisp (CRAM)                                        Python (CoraPlex)
=================================================  ==================================================
``(perform (an action (type going) ...))``         :meth:`Session.go` (``NavigateAction``)
``(perform (a motion (type moving-torso) ...))``   :meth:`Session.move_torso` (``MoveTorsoAction``)
``(park-arms)``, ``(park-arm arm)``                :meth:`Session.park_arms`, :meth:`Session.park_arm`
``(perform (an action (type looking) ...))``       :meth:`Session.look_at` (``LookAtAction``)
``(perform (an action (type detecting) ...))``     :meth:`Session.detect` (``DetectAction``)
``(perform (an action (type picking-up) ...))``    :meth:`Session.pick_up` (``PickUpAction``)
``(perform (an action (type placing) ...))``       :meth:`Session.place` (``PlaceAction``)
``(cpl:par ...)``                                  :meth:`Session.in_parallel` (``Parallel``)
``(handle-failure error (body) (recovery))``       ``try: body except error: recovery``
``(cpl:retry)``, ``with-retry-counters``           a loop over the remaining alternatives
``perception-object-not-found``                    :class:`ObjectNotDetected`
``manipulation-pose-unreachable``, ...             :data:`MANIPULATION_FAILURES` (``PlanFailure``)
``object-nowhere-to-be-found``                     :class:`ObjectNowhereToBeFound`
``object-unreachable``                             :class:`ObjectUnreachable`
``:left`` / ``:right`` (arms)                      ``'LEFT'`` / ``'RIGHT'``
=================================================  ==================================================

Every step is performed as a plan of its own, like each ``perform`` in Lisp, so a failure
surfaces where it happened and the recovery code can react to it. (CoraPlex can also put the
recovery into the plan itself, with ``cramph.composites.TryInOrder`` and
``cramph.failure_handling.HandledOnFailure``; the exercises keep the Lisp structure.)
"""

import math

from pr2_pick_place_exercises import poses
from pr2_pick_place_exercises.world import BOTTLE_HEIGHT, DrinkBottle, make_world, spawn_bottle


class ObjectNotDetected(Exception):
    """A detection saw no object of the requested type (``perception-object-not-found``)."""


class ObjectNowhereToBeFound(Exception):
    """All look directions (and torso heights) were tried without seeing the object."""


class ObjectUnreachable(Exception):
    """No grasp with either arm worked, or the object was not found from any base pose."""


def _manipulation_failures():
    from coraplex.plans.failures import PlanFailure
    return (PlanFailure,)


PERCEPTION_FAILURES = (ObjectNotDetected,)
MANIPULATION_FAILURES = _manipulation_failures()

ARMS = ('LEFT', 'RIGHT')


def other_arm(arm):
    return 'LEFT' if arm == 'RIGHT' else 'RIGHT'


# --- grasps --------------------------------------------------------------------------------

GRASPS = ('LEFT', 'RIGHT', 'FRONT', 'BACK')
"""``'(:left-side :right-side :front :back)``"""

GRASP_YAWS = {'FRONT': 0.0, 'BACK': math.pi, 'LEFT': -math.pi / 2, 'RIGHT': math.pi / 2}
"""Direction the gripper moves in to grasp, as a yaw in the bottle's frame.

A grasp's x-axis is the direction the gripper approaches along. The bottle stands with its frame
aligned to the world, and the robot faces +x at the table: ``FRONT`` comes from the robot's side
of the bottle, ``BACK`` from the far side, ``LEFT`` from its left (moving towards -y) and
``RIGHT`` from its right.
"""

SIDE_GRASP_HEIGHT = 0.12
"""Height above the bottle's base (m) of a side grasp: the widest part of the bottle."""
TOP_GRASP_HEIGHT = BOTTLE_HEIGHT - 0.03
"""Height above the bottle's base (m) of a top grasp: just below the cap."""


class Session:
    """The PR2 and its world, and a log of what the plans did."""

    def __init__(self, world=None, robot=None, verbose=True):
        if world is None:
            world, robot = make_world()
        self.world, self.robot = world, robot
        self.verbose = verbose
        self.events = []
        """``(kind, value)`` for every step, e.g. ``('look', 'left')``; read by the tests."""
        self.grasps = {}
        """How each arm holds its object: ``'FRONT'`` etc. or ``'TOP'``, by arm name."""

    # --- helpers -----------------------------------------------------------------------------

    def log(self, kind, value, text=None):
        self.events.append((kind, value))
        if self.verbose and text:
            print(text)

    def perform(self, *actions):
        """Perform actions, one after the other, as one plan in the simulated (kinematic) world.

        :raises PlanFailure: when the plan fails, e.g. a goal that cannot be reached.
        """
        from coraplex.plans.context_extensions import RobotAccess, StatementGrounding
        from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
        from cramph.context import StatechartContext
        from cramph.statechart import Statechart

        context = StatechartContext.with_extensions(
            world=self.world, extensions=[RobotAccess(robot=self.robot), StatementGrounding()])
        executor = KinematicallySimulatedPlanExecutor(context=context)
        statechart = Statechart(context=executor.context)
        for action in actions:
            statechart.add_node(node=action)
        try:
            executor.compile(statechart=statechart)
            executor.execute()
        finally:
            executor.close()

    def in_parallel(self, actions):
        """``cpl:par``: perform the actions in parallel."""
        from cramph.composites import Parallel
        self.perform(Parallel(nodes=list(actions)))

    def arm(self, name):
        """The robot's arm called ``name`` (``'LEFT'`` or ``'RIGHT'``)."""
        return {'LEFT': self.robot.left_arm, 'RIGHT': self.robot.right_arm}[name]

    def world_pose(self, x, y, z, quaternion=(0.0, 0.0, 0.0, 1.0)):
        from krrood_spatial_math.spatial_types import Pose
        return Pose.from_xyz_quaternion(x, y, z, *quaternion, reference_frame=self.world.root)

    def robot_pose(self, x, y, z):
        """A pose relative to the robot (``base_footprint``), as the Lisp look targets."""
        from krrood_spatial_math.spatial_types import Pose
        return Pose.from_xyz_rpy(x, y, z, reference_frame=self.robot.root)

    # --- actions -------------------------------------------------------------------------------

    def navigate_action(self, base_pose):
        from coraplex.robot_plans.actions.core.navigation import NavigateAction
        from krrood_spatial_math.spatial_types import Pose2D
        x, y, yaw = base_pose
        return NavigateAction(planar_goal_pose=Pose2D.from_xy_yaw(
            x, y, yaw, reference_frame=self.world.root))

    def torso_action(self, state):
        from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction
        from semantic_digital_twin.datastructures.definitions import TorsoState
        return MoveTorsoAction(torso_state=TorsoState[state])

    def park_action(self, arms):
        from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
        return ParkArmsAction(arms=[self.arm(name) for name in arms])

    def go(self, base_pose, name=None):
        self.log('go', name or base_pose, f'Going to {name or base_pose}')
        self.perform(self.navigate_action(base_pose))

    def move_torso(self, state):
        self.log('torso', state, f'Moving the torso {state.lower()}')
        self.perform(self.torso_action(state))

    def park_arms(self):
        self.log('park', 'both')
        self.perform(self.park_action(ARMS))

    def park_arm(self, arm):
        self.log('park', arm)
        self.perform(self.park_action([arm]))

    def look_at(self, target, name=None):
        """Point the head at ``target`` = (x, y, z) relative to the robot."""
        from coraplex.robot_plans.actions.core.navigation import LookAtAction
        self.log('look', name or target)
        self.perform(LookAtAction(look_target=self.robot_pose(*target)))

    def look_forward(self):
        self.look_at(poses.FORWARD_LOOK_COORDINATE, 'forward')

    def detect(self, object_type=DrinkBottle):
        """Detect an object of ``object_type``; return its annotation.

        :raises ObjectNotDetected: when the head camera does not see such an object.
        """
        from coraplex.datastructures.enums import DetectionTechnique
        from coraplex.plans.failures import PlanFailure
        from coraplex.robot_plans.actions.core.misc import DetectAction
        try:
            self.perform(DetectAction(technique=DetectionTechnique.TYPES,
                                      object_sem_annotation=object_type))
        except PlanFailure as failure:
            raise ObjectNotDetected(object_type.__name__) from failure
        # detection writes what it saw into the world; the annotation is the perceived object
        self.log('detected', object_type.__name__)
        return self.world.get_semantic_annotations_by_type(object_type)[0]

    def grasp(self, perceived, approach, vertical=None):
        """The grasp of ``perceived`` from side ``approach``, or from the top (``vertical='TOP'``)."""
        from krrood_spatial_math.spatial_types import Pose
        from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
        if vertical == 'TOP':
            # pointing down: the approach (x) axis turned to -z
            pose = Pose.from_xyz_rpy(z=TOP_GRASP_HEIGHT, pitch=math.pi / 2,
                                     reference_frame=perceived.root)
        else:
            pose = Pose.from_xyz_rpy(z=SIDE_GRASP_HEIGHT, yaw=GRASP_YAWS[approach],
                                     reference_frame=perceived.root)
        return GraspCandidate(perceived, pose)

    def pick_up(self, perceived, arm, approach='FRONT', vertical=None):
        from coraplex.robot_plans.actions.core.pick_up import PickUpAction
        self.perform(PickUpAction(grasp_candidate=self.grasp(perceived, approach, vertical),
                                  arm=self.arm(arm)))
        self.grasps[arm] = vertical or approach
        self.log('picked', (arm, approach) if vertical is None else (arm, approach, vertical))

    def place(self, perceived, destination, arm):
        """Put the object held by ``arm`` down at ``destination``.

        The bottle is round, so after a side grasp it is put down turned about its axis such that
        the gripper points the way the robot faces (the destination's own turn is not used). The
        arm reaches furthest that way: with the gripper pointing sideways, it cannot reach the top
        of the kitchen island.
        """
        from coraplex.robot_plans.actions.core.placing import PlaceAction
        (x, y, z), quaternion = destination
        approach = self.grasps.get(arm)
        if approach in GRASP_YAWS:
            world_T_robot = self.world.compute_forward_kinematics_np(self.world.root,
                                                                     self.robot.root)
            robot_yaw = math.atan2(world_T_robot[1, 0], world_T_robot[0, 0])
            quaternion = poses.yaw_quaternion(robot_yaw - GRASP_YAWS[approach])
        self.perform(PlaceAction(graspable=perceived, goal_pose=self.world_pose(x, y, z, quaternion),
                                 arm=self.arm(arm)))
        self.grasps.pop(arm, None)
        self.log('placed', (x, y, z))

    def go_near_table_torso_up_and_park(self):
        """The ``cpl:par`` block that starts every exercise."""
        self.log('go', 'near table', 'Moving to the table, raising the torso, parking the arms')
        self.in_parallel([self.navigate_action(poses.BASE_POSE_NEAR_TABLE),
                          self.torso_action(poses.TORSO_HEIGHT),
                          self.park_action(ARMS)])


# --- failure handling: different looking directions ------------------------------------------

def find_object(session, object_type=DrinkBottle):
    """Look in the three directions in turn until the object is detected (``find-object``)."""
    names = ('downward', 'left', 'right')
    directions = list(zip(names, poses.LOOK_DIRECTIONS))
    name, direction = directions.pop(0)
    session.look_at(direction, name)
    while True:
        try:
            return session.detect(object_type)
        except PERCEPTION_FAILURES:
            if directions:
                print('Perception error happened! Turning head.')
                session.look_forward()       # reset the head before turning again
                name, direction = directions.pop(0)
                session.look_at(direction, name)
                continue
            session.look_forward()
            raise ObjectNowhereToBeFound(object_type.__name__)


def find_object2(session, object_type=DrinkBottle):
    """``find-object`` that also changes the torso height when nothing is seen (``find-object2``)."""
    torso_heights = list(poses.TORSO_ALTERNATIVES)
    session.move_torso(poses.TORSO_HEIGHT)
    while True:
        try:
            return find_object(session, object_type)
        except ObjectNowhereToBeFound:
            if torso_heights:
                print('Perception error happened! Changing torso link position')
                session.move_torso(torso_heights.pop(0))
                continue
            print('All Torso link positions exhausted :(')
            raise


def find_from_base_poses(session, finder=find_object, object_type=DrinkBottle):
    """Try ``finder`` from the table, then from the alternative base poses (exercises 1 to 3)."""
    alternatives = [('near table towards island', poses.BASE_POSE_NEAR_TABLE_TOWARDS_ISLAND),
                    ('near sink surface', poses.BASE_POSE_NEAR_SINK_SURFACE)]
    while True:
        try:
            return finder(session, object_type)
        except (ObjectNowhereToBeFound, ObjectUnreachable):
            if alternatives:
                print('Changing the base to a new location to try finding the object')
                name, base_pose = alternatives.pop(0)
                session.go(base_pose, name)
                continue
            print('Exhausted all the locations to search. Cannot find the object')
            raise ObjectUnreachable(object_type.__name__)


# --- choosing the arm --------------------------------------------------------------------------

def get_preferred_arm(session, perceived):
    """The arm on the object's side of the robot (``get-preferred-arm``)."""
    robot_T_object = session.world.compute_forward_kinematics_np(session.robot.root,
                                                                 perceived.root)
    x, y = float(robot_T_object[0, 3]), float(robot_T_object[1, 3])
    if x > 0:                                    # object in front of the robot
        return 'LEFT' if y > 0 else 'RIGHT'
    return 'RIGHT' if y > 0 else 'LEFT'          # object behind the robot


# --- pick up with a specified arm, trying every grasp and then the other arm ------------------

def pick_up_object(session, perceived, arm):
    """Try every grasp with ``arm``, then once more with the other arm (``pick-up-object``).

    :return: the arm that holds the object.
    """
    arm_changes = 1
    while True:
        try:
            for grasp in GRASPS:
                try:
                    session.pick_up(perceived, arm, grasp)
                    return arm
                except MANIPULATION_FAILURES:
                    print(f'Grasping failed with {arm} arm and {grasp} grasp')
                    session.park_arms()
            print('No more grasp retries left :(')
            raise ObjectUnreachable(str(perceived))
        except ObjectUnreachable:
            print(f'Manipulation failed with the {arm} arm')
            if arm_changes == 0:
                print('No more arm change retries left :(')
                raise
            arm_changes -= 1
            arm = other_arm(arm)
            session.park_arms()


# --- the exercises ------------------------------------------------------------------------------

def _deliver(session, bottle, arm, base_pose=poses.BASE_POSE_NEAR_COUNTER,
             destination=poses.FINAL_OBJECT_DESTINATION, name='near counter'):
    """Common end of every exercise: park, go to the counter, place, park."""
    session.park_arm(arm)
    session.go(base_pose, name)
    session.place(bottle, destination, arm)
    session.park_arm(arm)


def move_bottle_exercise_1(bottle_pose=None, session=None):
    """Exercise 1: search from other base poses when the bottle is not found; right arm."""
    session = session or Session()
    spawn_bottle(session.world, bottle_pose or poses.EXERCISE_BOTTLE_POSES[1])
    session.go_near_table_torso_up_and_park()
    bottle = find_from_base_poses(session, find_object)
    arm = pick_up_object(session, bottle, 'RIGHT')
    _deliver(session, bottle, arm)
    return session


def move_bottle_exercise_2(bottle_pose=None, session=None):
    """Exercise 2: as exercise 1, but the arm is chosen by the bottle's side."""
    session = session or Session()
    spawn_bottle(session.world, bottle_pose or poses.EXERCISE_BOTTLE_POSES[2])
    session.go_near_table_torso_up_and_park()
    bottle = find_from_base_poses(session, find_object)
    arm = pick_up_object(session, bottle, get_preferred_arm(session, bottle))
    _deliver(session, bottle, arm)
    return session


def move_bottle_exercise_3(bottle_pose=None, session=None):
    """Exercise 3: as exercise 2, and the search also changes the torso height."""
    session = session or Session()
    spawn_bottle(session.world, bottle_pose or poses.EXERCISE_BOTTLE_POSES[3])
    session.go_near_table_torso_up_and_park()
    bottle = find_from_base_poses(session, find_object2)
    arm = pick_up_object(session, bottle, get_preferred_arm(session, bottle))
    _deliver(session, bottle, arm)
    return session


def move_bottle_exercise_4(bottle_pose=None, session=None):
    """Exercise 4: look down, detect, and pick the bottle from the top with the right arm.

    The Lisp version needed an extra ``(object-type-grasp :bottle :top)`` rule in
    cram_knowrob_pick_place for the placing action to accept a top grasp. CoraPlex measures the
    grasp for placing from how the object is held, so nothing has to be added. Held from the top,
    the bottle cannot be lifted high enough to stand on the island, so it goes into the sink.
    """
    session = session or Session()
    spawn_bottle(session.world, bottle_pose or poses.EXERCISE_BOTTLE_POSES[4])
    session.go_near_table_torso_up_and_park()
    session.look_at(poses.DOWNWARD_LOOK_COORDINATE, 'downward')
    bottle = session.detect(DrinkBottle)
    arm = 'RIGHT'
    session.pick_up(bottle, arm, 'FRONT', 'TOP')   # (grasp top)
    _deliver(session, bottle, arm, poses.BASE_POSE_NEAR_SINK, poses.SINK_DESTINATION, 'near sink')
    return session


EXERCISES = {1: move_bottle_exercise_1, 2: move_bottle_exercise_2,
             3: move_bottle_exercise_3, 4: move_bottle_exercise_4}
