"""Wrist poses and joint angles (robot-control.lisp of the Lisp tutorial).

A destination of the arm is a *pose of the wrist* in metres. Its orientation says where the
gripper points: rotated about y by ``pitch`` (0 is up, pi is down) and then about z by ``yaw``,
as ``(cl-tf:euler->quaternion :ay pitch :az yaw)`` in Lisp. :func:`compute_joint_angles` turns
such a pose into the five joint angles with the inverse kinematics of :mod:`kinematics`.

==============================================  =============================================
Lisp                                            Python
==============================================  =============================================
``(cl-tf:make-pose (cl-tf:make-3d-vector ...)``  ``wrist_pose(x, y, z, pitch, yaw)``
``(compute-joint-angles ?object-pose)``         ``compute_joint_angles(pose)``
(returns ``nil`` when unreachable)              raises :class:`PoseUnreachable`
==============================================  =============================================
"""

import math

from pycram.datastructures.pose import PoseStamped
from pycram.failures import PlanFailure
from pycram.tf_transformations import quaternion_from_euler, quaternion_matrix

from module11_pycram.kinematics import UnreachablePose, WristPose, inverse_kinematics


class PoseUnreachable(PlanFailure):
    """The arm cannot put its wrist at the pose.

    A :class:`~pycram.failures.PlanFailure`, so plans can recover from it (try another grasp,
    another brick ...), where the Lisp ``compute-joint-angles`` returned ``nil``.
    """

    def __init__(self, pose, reason):
        super().__init__(f'cannot reach {pose_to_text(pose)}: {reason}')
        self.pose = pose


def wrist_pose(x, y, z, pitch=math.pi, yaw=0.0):
    """Pose of the wrist at (x, y, z) metres, gripper rotated by ``pitch`` then ``yaw`` (rad)."""
    orientation = quaternion_from_euler(0.0, pitch, yaw)
    return PoseStamped.from_list([x, y, z], list(orientation))


def pitch_and_yaw(pose):
    """The ``pitch`` and ``yaw`` (rad) of a pose made by :func:`wrist_pose`.

    The rotation is Rz(yaw) Ry(pitch): its middle column depends on the yaw only and its last row
    on the pitch only, so both come out exactly, also for a gripper pointing straight down (the
    case the Lisp version had to patch after its Euler-angle conversion).
    """
    o = pose.orientation
    m = quaternion_matrix([o.x, o.y, o.z, o.w])
    pitch = math.atan2(-m[2][0], m[2][2])
    yaw = math.atan2(-m[0][1], m[1][1])
    return pitch, yaw


def compute_joint_angles(pose):
    """Joint angles (rad) of Joint1..Joint5 that put the wrist at ``pose``.

    :raises PoseUnreachable: if the arm cannot reach the pose.
    """
    pitch, yaw = pitch_and_yaw(pose)
    if pitch > 0:       # as in Lisp: the arm only bends the wrist one way
        pitch = -pitch
    yaw = -yaw          # the gripper roll turns the opposite way of the yaw
    p = pose.position
    target = WristPose(p.x * 1000.0, p.y * 1000.0, p.z * 1000.0,
                       round(math.degrees(pitch), 6), round(math.degrees(yaw), 6))
    try:
        return inverse_kinematics(target)
    except UnreachablePose as error:
        raise PoseUnreachable(pose, str(error)) from None


def pose_to_text(pose):
    """``(x, y, z) mm, pitch, yaw deg`` of a wrist pose, for messages."""
    pitch, yaw = pitch_and_yaw(pose)
    p = pose.position
    return (f'({p.x * 1000:.0f}, {p.y * 1000:.0f}, {p.z * 1000:.0f}) mm, '
            f'pitch {math.degrees(pitch):.0f}, yaw {math.degrees(yaw):.0f} deg')
