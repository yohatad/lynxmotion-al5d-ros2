"""Fixtures: a headless world model with the TurtleBot, and a turtlesim without a window."""

import os
import signal
import subprocess
import time

import pytest


@pytest.fixture(scope='session')
def world_and_robot():
    from cram_beginner_tutorial_pycram.process_modules import make_world
    world, robot = make_world()
    yield world, robot
    world.exit()


@pytest.fixture
def world(world_and_robot):
    """The TurtleBot back where turtlesim starts its turtle."""
    from cram_beginner_tutorial_pycram.process_modules import set_turtle_pose_in_world
    set_turtle_pose_in_world(5.544, 5.544, 0.0)
    return world_and_robot


@pytest.fixture(scope='session')
def turtlesim():
    """turtlesim_node with Qt's offscreen platform; skipped when turtlesim is not installed.

    It runs in a process group of its own: ``ros2 run`` starts turtlesim_node as a child, and
    stopping only ``ros2 run`` would leave the turtle running (a second turtle1 then publishes
    poses on the same topic).
    """
    from cram_beginner_tutorial_pycram.control_turtlesim import Turtle
    from cram_beginner_tutorial_pycram.process_modules import _Real
    from pycram.ros import node

    if node.count_publishers('/turtle1/pose') > 0:
        pytest.skip('another turtlesim is already running')
    env = dict(os.environ, QT_QPA_PLATFORM='offscreen')
    try:
        process = subprocess.Popen(['ros2', 'run', 'turtlesim', 'turtlesim_node'], env=env,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                   start_new_session=True)
    except FileNotFoundError:
        pytest.skip('ros2 is not on the PATH')

    def stop():
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)

    _Real.turtle = Turtle('turtle1')
    if not _Real.turtle.wait_for_pose(timeout=20.0):
        stop()
        pytest.skip('turtlesim did not start')
    yield _Real.turtle
    stop()
    _Real.turtle = None
    time.sleep(0.5)
