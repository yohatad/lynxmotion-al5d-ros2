"""real_robot: the process module talks to the arm over ROS 2 (a fake arm here, Gazebo in use)."""

import math
import threading
import time

import pytest

from pycram.process_module import real_robot

from module11_pycram import process_modules
from module11_pycram.action_designators import PickAndPlaceAction, brick_pose
from module11_pycram.joint_states import COMMAND_TOPIC, ORDER, STATE_TOPIC, arrived
from module11_pycram.robot import HOME, spawn_brick


class FakeArm:
    """Publishes the joint states of an arm that moves to each command in ``steps`` updates."""

    def __init__(self, steps=5, rate=100.0):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64MultiArray

        self.node = rclpy.create_node('fake_al5d')
        self.state = list(HOME)
        self.target = list(HOME)
        self.steps = steps
        self.commands = []
        self._JointState = JointState
        self._publisher = self.node.create_publisher(JointState, STATE_TOPIC, 10)
        self.node.create_subscription(Float64MultiArray, COMMAND_TOPIC, self._on_command, 10)
        self.node.create_timer(1.0 / rate, self._tick)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_command(self, message):
        self.commands.append(list(message.data))
        self.target = list(message.data)

    def _tick(self):
        self.state = [s + (t - s) / self.steps for s, t in zip(self.state, self.target)]
        message = self._JointState(name=list(ORDER), position=self.state)
        message.header.stamp = self.node.get_clock().now().to_msg()
        self._publisher.publish(message)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()


@pytest.fixture
def fake_arm():
    arm = FakeArm()
    process_modules.AL5DNavigationReal.arm = None       # a fresh interface for every test
    yield arm
    arm.close()
    process_modules.AL5DNavigationReal.arm = None


def test_arrived_uses_a_fine_tolerance_for_the_gripper():
    command = [0, 0, 0, 0, 0, 0.030]
    state = dict(zip(ORDER, [0.01, 0, 0, 0, 0, 0.0295]))
    assert arrived(command, state)
    state['Gripper'] = 0.015                 # 15 mm off: within 0.02, but not arrived
    assert not arrived(command, state)


def test_pick_and_place_on_the_arm(world, fake_arm):
    _, robot = world
    brick = spawn_brick(-0.06, 0.175, theta=math.pi / 2)
    plan = PickAndPlaceAction.description(brick_pose(-0.06, 0.175, theta=math.pi / 2),
                                          brick_pose(0.06, 0.175, theta=math.pi / 2))
    with real_robot:
        plan.perform()
    assert len(fake_arm.commands) == 10                 # one command per motion
    assert [command[5] for command in fake_arm.commands][:4] == pytest.approx(
        [0.030, 0.030, 0.030, 0.015])                   # open, then kept while moving, closed
    # the world model follows the arm and carried the brick along
    assert brick.get_position().x == pytest.approx(0.06, abs=0.002)
    assert brick not in robot.attachments
    assert robot.get_joint_position('Joint1') == pytest.approx(fake_arm.state[0], abs=0.02)


def test_no_arm(world):
    from module11_pycram.joint_states import ArmInterface, ArmNotFound
    interface = ArmInterface()
    start = time.monotonic()
    with pytest.raises(ArmNotFound):
        interface.wait_for_arm(timeout=0.5)
    assert time.monotonic() - start < 2
