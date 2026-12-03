"""The process modules drive a real (offscreen) turtlesim."""

import math
import time
import unittest

from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import pytest


@pytest.mark.launch_test
def generate_test_description():
    turtlesim = Node(package='turtlesim', executable='turtlesim_node', output='screen',
                     additional_env={'QT_QPA_PLATFORM': 'offscreen'})
    return LaunchDescription([turtlesim, launch_testing.actions.ReadyToTest()])


class TestProcessModulesOnTurtlesim(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        from cram_my_beginner_tutorial import runtime
        cls.runtime = runtime
        cls.turtle = runtime.start('turtle1', node_name='cram_tutorial_test')
        assert runtime.wait_for_pose(cls.turtle, timeout=60.0), 'turtlesim never published a pose'

    @classmethod
    def tearDownClass(cls):
        cls.runtime.stop()

    def test_1_move_reaches_the_goal(self):
        from cram_my_beginner_tutorial.process_modules import move
        for x, y in [(8.0, 5.5), (8.0, 8.0), (3.0, 3.0)]:
            reached = move(self.turtle, x, y)
            time.sleep(0.3)   # let the stop command take effect
            pose = self.turtle.pose.value
            self.assertTrue(reached, f'goal ({x}, {y}) not reached in 60 s, the turtle is at '
                                     f'({pose.x:.2f}, {pose.y:.2f})')
            # stops within the 0.1 m threshold plus what it travels before the stop arrives
            self.assertLess(math.hypot(pose.x - x, pose.y - y), 0.3,
                            f'stopped at ({pose.x:.2f}, {pose.y:.2f}) for goal ({x}, {y})')

    def test_2_drive_moves_the_turtle(self):
        from cram_my_beginner_tutorial.process_modules import drive
        before = self.turtle.pose.value
        self.assertTrue(drive(self.turtle, 1.0, 0.0))
        # turtlesim applies a command for one second, so the turtle normally drives 1 m. On a
        # slow computer turtlesim pauses: it then publishes the new pose late, and drives
        # anywhere from 0.3 to 3.5 m. So wait for the turtle and only check that it drove.
        deadline = time.monotonic() + 15.0
        moved = 0.0
        while moved <= 0.1 and time.monotonic() < deadline:
            time.sleep(0.1)
            after = self.turtle.pose.value
            moved = math.hypot(after.x - before.x, after.y - before.y)
        self.assertGreater(moved, 0.1, 'the turtle did not drive in 15 s')

    def test_3_set_pen_is_answered(self):
        from cram_my_beginner_tutorial.process_modules import set_pen
        self.assertTrue(set_pen(self.turtle, r=255, g=0, b=0, width=3))
        self.assertTrue(set_pen(self.turtle, off=1))

    def test_4_pm_execute_needs_a_running_process_module(self):
        from cram_my_beginner_tutorial.motion_designators import a_motion
        from cram_my_beginner_tutorial.process_modules import pm_execute, ProcessModuleError
        with self.assertRaises(ProcessModuleError):
            pm_execute('turtlesim-navigation', a_motion(type='driving', speed=1.0))
