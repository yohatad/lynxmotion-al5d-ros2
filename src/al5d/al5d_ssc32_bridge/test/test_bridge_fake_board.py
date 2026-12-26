"""
The bridge node against a fake SSC-32U on a pseudo-terminal (no hardware needed).

Checks the exact bytes the board receives for arm commands, that nothing is sent before the first
command or for an unchanged one, the rate limit, the limits, the joint states read back with QP,
and that the port's terminal settings are restored when the node stops.
"""

import math
import os
import re
import select
import tempfile
import termios
import threading
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

COMMANDS = '/lynxmotion_al5d/joints_positions/commands'
STATES = '/al5d_real/joint_states'
HOME = [0.0, math.pi / 2, -math.pi / 2, 0.0, 0.0, 0.030]

# robot_3_config.txt as calibrated when this test was written (a copy, so that a new calibration
# of module 4's file does not change the expected bytes)
ROBOT_3 = """COM       /dev/ttyUSB0
BAUD      9600
SPEED     500
CHANNEL   0 1 2 3 4 5
HOME      1510 1450 1470 1410 1470 1000
DEGREE    10.0 8.5 11.5 9.7 10.0 40.0
EFFECTOR  -2 -3 110
WRIST     LIGHTWEIGHT
CURRENT   0 1.57 -1.57 0 0 0
SIMULATOR FALSE
"""


class FakeBoard:
    """
    Answers like an SSC-32U on the master side of a pseudo-terminal.

    VER gives the version, QP<ch> one byte (pulse / 10; 0 for a channel not moved since power-up);
    move lines are recorded and update the pulses.
    """

    def __init__(self, pulses):
        self.master, self.slave = os.openpty()
        self.path = os.ttyname(self.slave)
        self.settings = termios.tcgetattr(self.slave)   # cooked, like a fresh /dev/ttyUSB0
        self.pulses = dict(pulses)
        self.lines = []
        self.moves = []
        self.received = bytearray()
        self.raw_while_running = False
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        pending = b''
        while self.running:
            ready, _, _ = select.select([self.master], [], [], 0.05)
            if not ready:
                continue
            try:
                data = os.read(self.master, 1024)
            except OSError:
                return
            with self.lock:
                self.received += data
            pending += data
            while b'\r' in pending:
                line, pending = pending.split(b'\r', 1)
                self._answer(line.decode())

    def _answer(self, line):
        if not termios.tcgetattr(self.slave)[3] & termios.ICANON:
            self.raw_while_running = True
        text = line.strip()
        with self.lock:
            self.lines.append(line)
        if text == 'VER':
            os.write(self.master, b'SSC32-V2.50USB\r')
        elif text.startswith('QP'):
            os.write(self.master, bytes([self.pulses.get(int(text[2:]), 0) // 10]))
        else:
            with self.lock:
                self.moves.append(line)
                for channel, pulse in re.findall(r'#(\d+)P(\d+)', text):
                    self.pulses[int(channel)] = int(pulse)

    def move_count(self):
        with self.lock:
            return len(self.moves)


@pytest.mark.launch_test
def generate_test_description():
    # channel 0 was moved before (by another program); the others not since power-up: they read
    # 0, or (seen on the real board) 2550
    board = FakeBoard({0: 1500, 3: 2550})
    config = os.path.join(tempfile.mkdtemp(), 'robot_3_config.txt')
    with open(config, 'w') as f:
        f.write(ROBOT_3)
    bridge = launch_ros.actions.Node(
        package='al5d_ssc32_bridge', executable='ssc32_bridge', output='screen',
        parameters=[{'port': board.path, 'config': config,
                     'joint_states_rate': 5.0, 'send_rate': 10.0}])
    return (launch.LaunchDescription([bridge, launch_testing.actions.ReadyToTest()]),
            {'board': board, 'bridge': bridge})


def command(**changes):
    values = list(HOME)
    for index, value in changes.items():
        values[int(index[1:])] = value
    return values


class TestBridge(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('fake_commander')
        cls.publisher = cls.node.create_publisher(Float64MultiArray, COMMANDS, 10)
        cls.states = []
        cls.node.create_subscription(JointState, STATES, cls.states.append, 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, condition, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return condition()

    def spin_for(self, seconds):
        self.spin_until(lambda: False, seconds)

    def publish(self, values):
        message = Float64MultiArray()
        message.data = [float(v) for v in values]
        self.publisher.publish(message)

    def send_and_wait(self, board, values):
        count = board.move_count()
        self.publish(values)
        self.assertTrue(self.spin_until(lambda: board.move_count() > count),
                        f'no move for {values}')
        self.spin_for(0.3)   # nothing else should follow
        self.assertEqual(board.move_count(), count + 1)
        return board.moves[-1]

    def test_1_startup_queries_and_no_move(self, proc_output, board):
        proc_output.assertWaitFor('Waiting for commands', timeout=30)
        self.assertEqual(board.lines[:7], ['VER'] + [f'QP{c}' for c in range(6)])
        proc_output.assertWaitFor('Board firmware: SSC32-V2.50USB', timeout=5)
        proc_output.assertWaitFor(re.compile(
            r'Joint2 \(channel 1\) reads 0 us, Joint3 \(channel 2\) reads 0 us, '
            r'Joint4 \(channel 3\) reads 2550 us, .*Gripper \(channel 5\) reads 0 us: .*'
            r'AT FULL SPEED'), timeout=5)
        # joint states: only the channel that reports a position, Joint1 at 1500 us = -1 degree
        self.assertTrue(self.spin_until(lambda: self.states, 10.0), 'no joint states')
        self.assertEqual(list(self.states[-1].name), ['Joint1'])
        self.assertAlmostEqual(self.states[-1].position[0], math.radians(-1.0), places=9)
        self.spin_for(0.5)
        self.assertEqual(board.moves, [], 'the bridge moved the arm before any command')

    def test_2_home_command_exact_bytes(self, proc_output, board):
        self.assertTrue(self.spin_until(lambda: self.publisher.get_subscription_count() > 0))
        line = self.send_and_wait(board, HOME)
        self.assertEqual(
            line, ' #0P1510S500 #1P1450S500 #2P1470S500 #3P1410S500 #4P1470S500 #5P1000S1000')
        with board.lock:
            self.assertIn(b' #0P1510S500 #1P1450S500 #2P1470S500 #3P1410S500 #4P1470S500 '
                          b'#5P1000S1000\r', bytes(board.received))
        proc_output.assertWaitFor(
            re.compile(r'First command for Joint2, .*Gripper: at full speed'), timeout=5)

    def test_3_unchanged_commands_send_nothing(self, board):
        count = board.move_count()
        for _ in range(5):
            self.publish(HOME)
            self.spin_for(0.15)
        self.spin_for(0.3)
        self.assertEqual(board.move_count(), count)

    def test_4_only_the_changed_servo_is_sent(self, board):
        self.assertEqual(self.send_and_wait(board, command(j0=math.radians(10))), ' #0P1610S500')
        self.assertEqual(self.send_and_wait(board, command(j0=math.radians(10), j5=0.015)),
                         ' #5P1600S1000')
        # Joint5 +10 degrees is module 4's roll -10: the lightweight wrist servo goes up
        self.assertEqual(
            self.send_and_wait(board, command(j0=math.radians(10), j4=math.radians(10), j5=0.015)),
            ' #4P1570S500')

    def test_5_slider_drags_are_rate_limited(self, board):
        count = board.move_count()
        start = time.monotonic()
        for degree in range(20):    # 20 commands in 0.2 s
            self.publish(command(j0=math.radians(degree)))
            self.spin_for(0.01)
        elapsed = time.monotonic() - start
        self.spin_for(0.5)
        sent = board.moves[count:]
        # at most 10 per second (plus the first one at once), and the last target arrives
        self.assertLessEqual(len(sent), int(elapsed * 10) + 2, sent)
        self.assertGreaterEqual(len(sent), 1)
        self.assertEqual(sent[-1], ' #0P1700S500')

    def test_6_invalid_commands_are_ignored(self, proc_output, board):
        count = board.move_count()
        self.publish(command(j1=math.nan))
        self.publish(command(j3=math.inf))
        self.publish(HOME[:5])
        self.spin_for(0.6)
        self.assertEqual(board.move_count(), count)
        proc_output.assertWaitFor('Ignoring a command', timeout=5)

    def test_7_values_beyond_the_limits_are_limited(self, proc_output, board):
        # the gripper is limited to 30 mm open, which it already is: only joints 1 and 3 move
        line = self.send_and_wait(board, command(j0=2.0, j2=-0.01, j5=0.0317))
        self.assertEqual(line, ' #0P2410S500 #2P500S500')
        proc_output.assertWaitFor('Joint1 2.000 rad', timeout=5)
        proc_output.assertWaitFor(re.compile(r'Joint3 would need a pulse of \d+ us'), timeout=5)
        proc_output.assertWaitFor('Gripper 0.0317 m', timeout=5)

    def test_8_joint_states_follow_the_board(self, board):
        self.send_and_wait(board, HOME)
        self.states.clear()
        self.assertTrue(self.spin_until(lambda: self.states, 5.0))
        self.states.clear()   # the next one is read after the move
        self.assertTrue(self.spin_until(lambda: self.states, 5.0))
        state = self.states[-1]
        self.assertEqual(list(state.name),
                         ['Joint1', 'Joint2', 'Joint3', 'Joint4', 'Joint5', 'Gripper'])
        for value, expected in zip(state.position, HOME):
            self.assertAlmostEqual(value, expected, places=9)


@launch_testing.post_shutdown_test()
class TestAfterShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, bridge):
        launch_testing.asserts.assertExitCodes(proc_info, process=bridge)

    def test_port_was_raw_while_running(self, board):
        self.assertTrue(board.raw_while_running)

    def test_terminal_settings_are_restored(self, board):
        board.running = False
        self.assertEqual(termios.tcgetattr(board.slave), board.settings)

    def test_port_can_be_opened_again(self, board):
        fd = os.open(board.path, os.O_RDWR | os.O_NOCTTY)
        os.close(fd)
