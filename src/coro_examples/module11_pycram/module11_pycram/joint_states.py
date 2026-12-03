"""The arm's joint states as a fluent, and the joint commands (joint-states.lisp and
position-publisher.lisp of the Lisp tutorial).

A *fluent* is a value that changes over time and that a plan can wait for. Here it holds the
latest joint states of the arm (Gazebo or the real AL5D), and :meth:`ArmInterface.move_joints`
publishes a command and waits on a fluent that becomes true when the arm has arrived. The Lisp
version slept a fixed time (``*default-sleep-time*``) after every command instead.

=====================================================  =====================================
Lisp                                                   Python
=====================================================  =====================================
``*robot-joint-states-msg*`` (``cpl:make-fluent``)     ``ArmInterface.joint_states``
``(joint-states names)``                               ``arm.positions(names)``
``(publish-joint-positions joint-positions)``          ``arm.publish(positions)``
``(set-joint-positions ...)`` + ``(sleep ...)``         ``arm.move_joints(positions)``
``(cpl:wait-for (fl< ...))``                           ``fluent.wait_for(timeout)``
=====================================================  =====================================
"""

import math
import time

from pycram.fluent import Fluent

from module11_pycram.kinematics import ARM_JOINTS
from module11_pycram.robot import GRIPPER_JOINT

#: Six values: Joint1..Joint5 (rad) and the gripper opening (m), as the arm controller expects
COMMAND_TOPIC = '/lynxmotion_al5d/joints_positions/commands'
STATE_TOPIC = '/lynxmotion_al5d/joint_states'
ORDER = ARM_JOINTS + (GRIPPER_JOINT,)


class ArmNotFound(RuntimeError):
    """Nobody listens on the command topic: neither Gazebo nor a driver of the real arm runs."""


def arrived(command, state, tolerance=0.02, gripper_tolerance=0.001):
    """Whether ``state`` (``{joint: value}``) matches the six-value ``command``.

    The arm joints must be within ``tolerance`` (rad), the gripper within ``gripper_tolerance``
    (m): its whole range is 32 mm, so the angle tolerance would accept any opening.
    """
    limits = [tolerance] * 5 + [gripper_tolerance]
    return all(name in state and abs(state[name] - value) < limit
               for name, value, limit in zip(ORDER, command, limits))


class ArmInterface:
    """Publisher and joint-state fluent of the arm, on PyCRAM's ROS 2 node.

    :param node: the ROS 2 node to use; PyCRAM's own node (spun in the background) by default
    """

    def __init__(self, node=None, tolerance=0.02, gripper_tolerance=0.001):
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64MultiArray

        if node is None:
            from pycram.ros import node
        self.node = node
        self.tolerance = tolerance
        self.gripper_tolerance = gripper_tolerance
        self.last_command = None
        """The six values sent last (``*current-positions*`` in Lisp); None before the first."""
        self.joint_states = Fluent(name='robot-joint-states')
        """``{joint: position}`` of the latest joint state message (None before the first)."""
        self._message_type = Float64MultiArray
        self._publisher = node.create_publisher(Float64MultiArray, COMMAND_TOPIC, 10)
        self._subscription = node.create_subscription(JointState, STATE_TOPIC, self._on_state, 10)

    def _on_state(self, message):
        state = dict(self.joint_states.get_value() or {})
        state.update(zip(message.name, message.position))
        self.joint_states.set_value(state)

    def positions(self, names=ORDER):
        """Latest positions of the joints ``names``; None for a joint not reported yet."""
        state = self.joint_states.get_value() or {}
        return [state.get(name) for name in names]

    def wait_for_arm(self, timeout=30.0):
        """Block until the arm controller listens and the joint states arrive."""
        deadline = time.monotonic() + timeout
        while (self._publisher.get_subscription_count() < 1
               or self.joint_states.get_value() is None):
            if time.monotonic() > deadline:
                raise ArmNotFound(
                    f'no arm on {COMMAND_TOPIC} / {STATE_TOPIC}: is the simulator running '
                    '(ros2 launch lynxmotion_al5d_description sim.launch.py)?')
            time.sleep(0.05)

    def publish(self, positions):
        """Send six joint values to the arm without waiting."""
        command = [float(value) for value in positions]
        if len(command) != 6 or not all(math.isfinite(value) for value in command):
            raise ValueError(f'expected six finite joint values, got {positions}')
        message = self._message_type()
        message.data = command
        self._publisher.publish(message)
        self.last_command = command

    def move_joints(self, positions, timeout=20.0):
        """Send six joint values and wait until the joint states report them.

        :return: True when the arm arrived within ``timeout`` seconds, False otherwise.
        """
        command = [float(value) for value in positions]
        # a fluent that is True once the arm is there, None before (PyCRAM's convention): it is
        # recomputed whenever a joint state message changes the joint-state fluent
        there = Fluent(lambda: True if arrived(command, self.joint_states.get_value() or {},
                                               self.tolerance, self.gripper_tolerance) else None,
                       name='arrived')
        self.joint_states.add_child(there)
        try:
            self.publish(command)
            return bool(there.wait_for(timeout))
        finally:
            self.joint_states._children.remove(there)   # Fluent has no public way to do this
