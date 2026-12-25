"""Action designators in the world model (simulated_robot)."""

import math

import pytest

from pycram.process_module import simulated_robot

from module11_pycram.action_designators import (DemoAction, GoHomeAction, PickAction,
                                                PickAndPlaceAction, brick_pose)
from module11_pycram.robot import HOME, spawn_brick
from module11_pycram.kinematics import ARM_JOINTS


def _xy(obj):
    p = obj.get_position()
    return p.x, p.y


def test_go_home_reaches_the_home_joints(world):
    _, robot = world
    robot.set_multiple_joint_positions({'Joint2': 1.0, 'Joint5': 1.0})
    with simulated_robot:
        GoHomeAction.description().perform()
    assert [robot.get_joint_position(name) for name in ARM_JOINTS] == pytest.approx(HOME[:5])


@pytest.mark.parametrize('theta_from, theta_to', [(90, 0), (0, 45)])
def test_pick_and_place_moves_the_brick(world, theta_from, theta_to):
    _, robot = world
    brick = spawn_brick(-0.06, 0.175, theta=math.radians(theta_from))
    plan = PickAndPlaceAction.description(brick_pose(-0.06, 0.175, theta=math.radians(theta_from)),
                                          brick_pose(0.06, 0.2, theta=math.radians(theta_to)))
    with simulated_robot:
        plan.perform()
    assert _xy(brick) == pytest.approx((0.06, 0.2), abs=1e-5)
    assert brick.get_position().z == pytest.approx(0.0048, abs=1e-6)
    assert brick not in robot.attachments            # the gripper let go


def test_pick_holds_only_the_brick_between_the_fingers(world):
    _, robot = world
    target = spawn_brick(-0.06, 0.175, theta=math.pi / 2, name='brick_target')
    other = spawn_brick(0.06, 0.175, theta=math.pi / 2, name='brick_other')
    with simulated_robot:
        PickAction.description(brick_pose(-0.06, 0.175, theta=math.pi / 2)).perform()
    assert list(robot.attachments) == [target]
    assert target.get_position().z > 0.02            # lifted
    assert _xy(other) == pytest.approx((0.06, 0.175))


def test_the_plan_tree_has_the_motions_under_the_actions(world):
    spawn_brick(-0.06, 0.175, theta=math.pi / 2)
    plan = PickAction.description(brick_pose(-0.06, 0.175, theta=math.pi / 2))
    with simulated_robot:
        plan.perform()
    names = [repr(node) for node in plan.nodes]
    assert names.count('<MovingMotion>') == 3       # approach, down, up
    assert names.count('<GraspingMotion>') == 2     # open, close
    assert names.count('<ApproachAction>') == 2


def test_demo_shows_the_gripper_and_leaves_the_brick(world):
    _, robot = world
    brick = spawn_brick(0.0, 0.187, theta=math.pi / 2)
    with simulated_robot:
        DemoAction.description().perform()
    # as in Lisp, the gripper closes after steps 1 and 7, both times 5 cm above the brick: the
    # demo shows the motions and never takes the brick
    assert brick not in robot.attachments
    assert _xy(brick) == pytest.approx((0.0, 0.187))
    assert [robot.get_joint_position(name) for name in ARM_JOINTS] == pytest.approx(HOME[:5])


def test_the_parked_arm_is_home_turned_aside():
    """``ParkAction`` takes the arm out of the overhead camera's view."""
    from module11_pycram.action_designators import PARK_BASE, park_pose
    from module11_pycram.robot_control import compute_joint_angles
    assert compute_joint_angles(park_pose()) == pytest.approx((PARK_BASE, HOME[1], HOME[2], 0.0, 0.0), abs=1e-3)


def test_the_world_model_knows_when_the_gripper_holds_a_brick(world):
    """``holding_brick``: in the world model, whether a brick is attached to the gripper."""
    from module11_pycram.process_modules import holding_brick
    _, robot = world
    assert not holding_brick()
    brick = spawn_brick(-0.06, 0.175, theta=math.radians(90))
    with simulated_robot:
        PickAction.description(brick_pose(-0.06, 0.175, theta=math.radians(90))).perform()
    assert holding_brick()
    robot.detach_all()
    assert not holding_brick()
