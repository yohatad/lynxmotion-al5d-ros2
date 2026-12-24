"""Test fixtures: one headless world model for the whole session, cleaned before every test.

The tests need PyCRAM (``src/third_party/pycram`` and ``~/cram/pycram_venv``) and the course
workspace (for the AL5D model); only ``test_kinematics.py`` runs without them.
"""

import importlib.util

import pytest

#: Test files that need PyCRAM
PYCRAM_TESTS = ('test_actions.py', 'test_commands.py', 'test_designators.py', 'test_gazebo.py',
                'test_plans.py', 'test_real_robot.py', 'test_robot_control.py')

_HAS_PYCRAM = importlib.util.find_spec('pycram') is not None

collect_ignore = [] if _HAS_PYCRAM else list(PYCRAM_TESTS)


@pytest.hookimpl(tryfirst=True)
def pytest_ignore_collect(collection_path):
    """Leave out the PyCRAM tests when PyCRAM is not installed (see module11's conftest)."""
    if not _HAS_PYCRAM and collection_path.name in PYCRAM_TESTS:
        return True
    return None


def pytest_report_header(config):
    if _HAS_PYCRAM:
        return 'module11_pycram: PyCRAM found'
    return 'module11_pycram: PyCRAM NOT found, only the kinematics tests are collected'


@pytest.fixture(scope='session')
def world_and_robot():
    from module11_pycram.robot import make_world
    world, robot = make_world()
    yield world, robot
    world.exit()


@pytest.fixture
def world(world_and_robot):
    """The world with the arm at home, gripper open, no bricks; returns ``(world, robot)``."""
    from module11_pycram.robot import HOME, joint_values
    world, robot = world_and_robot
    robot.detach_all()
    for obj in list(world.objects):
        if obj.name.startswith('brick'):
            obj.remove()
    robot.set_multiple_joint_positions(joint_values(HOME))
    return world, robot
