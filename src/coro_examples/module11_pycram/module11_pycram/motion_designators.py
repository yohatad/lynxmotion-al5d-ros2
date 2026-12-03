"""Motion designators of the AL5D (motion-designators.lisp of the Lisp tutorial).

A motion designator is the lowest level of a plan: one movement of the robot. Performing it
hands it to the process module of the current robot, which decides *how* to execute it: in the
world model (``simulated_robot``) or on Gazebo or the real arm (``real_robot``).

In Lisp a motion designator was a list of key-value pairs, and Prolog rules
(``motion-grounding``) turned it into a command such as ``(move-to ?destination)``. In PyCRAM a
motion designator is a dataclass: its class says what kind of motion it is, its fields are the
parameters, and ``perform()`` finds the process module.

===================================================  ==========================================
Lisp                                                 Python
===================================================  ==========================================
``(a motion (type moving) (destination ?pose))``     ``MovingMotion(destination=pose)``
``(a motion (type grasping) (distance ?d))``         ``GraspingMotion(distance=d)``
``(exe:perform motion-designator)``                  ``motion.perform()``
===================================================  ==========================================

``@with_plan`` makes every motion a node of the plan it is performed in, so the plan tree shows
each motion under the action that performed it. (It also turns the class into a function that
returns that node, which is why the process module looks at ``command``, the grounded command of
the Lisp rules, and not at the class.)
"""

from dataclasses import dataclass

from pycram.datastructures.pose import PoseStamped
from pycram.plan import with_plan
from pycram.process_module import ProcessModuleManager
from pycram.robot_plans.motions.base import BaseMotion


@with_plan
@dataclass
class MovingMotion(BaseMotion):
    """Move the wrist to ``destination`` (a pose from :func:`robot_control.wrist_pose`)."""

    destination: PoseStamped
    command = 'move-to'

    def perform(self):
        return ProcessModuleManager().get_manager().navigation().execute(self)


@with_plan
@dataclass
class GraspingMotion(BaseMotion):
    """Open or close the gripper to ``distance`` metres between the fingers."""

    distance: float
    command = 'grasp'

    def perform(self):
        return ProcessModuleManager().get_manager().navigation().execute(self)
