"""The joint goal every AL5D action is made of.

In CoraPlex a motion is a Giskard task: the actions of a plan create the tasks they need when
they join the statechart. The AL5D actions all move named joints to target positions with a
``JointPositionList``, which counts as reached once every joint is within its ``threshold``.

The threshold matters for the gripper: the arm joints are in radians, but the gripper moves only
0.032 m in total, so a coarse tolerance such as 0.01 would stop a request for 15 mm after about
7 mm. It has a tolerance of its own, as half a millimetre decides whether it holds a brick.
"""

from giskardpy.motion_statechart.tasks.joint_tasks import JointPositionList
from semantic_digital_twin.datastructures.joint_state import JointState

#: Tolerance of the arm joints: 1 mrad
DEFAULT_TOLERANCE = 0.001
#: Tolerance of the gripper: 0.2 mm
GRIPPER_TOLERANCE = 0.0002


def joint_goal(world, names, positions, tolerance=DEFAULT_TOLERANCE):
    """A task moving the joints ``names`` of ``world`` to ``positions`` within ``tolerance``.

    :param names: joint names (``Joint1`` ... ``Joint5``, ``Gripper``)
    :param positions: target positions in the order of ``names`` (radians; metres for the gripper)
    """
    connections = [world.get_connection_by_name(name) for name in names]
    return JointPositionList(
        goal_state=JointState.from_mapping(dict(zip(connections, positions))),
        threshold=tolerance,
        name=f'move {", ".join(names)}',
    )
