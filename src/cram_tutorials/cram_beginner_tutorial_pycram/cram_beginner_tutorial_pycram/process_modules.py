"""Process modules of the turtle (process-modules.lisp of the Lisp tutorial).

Two process modules, as in Lisp: navigation (driving and moving) and pen control. Each has a
simulated version, which moves PyCRAM's TurtleBot in the world model, and a real one, which
drives turtlesim. ``with simulated_robot:`` or ``with real_robot:`` chooses.

=========================================================  =================================
Lisp                                                       Python
=========================================================  =================================
``(def-process-module turtlesim-navigation (desig) ...)``  :class:`TurtlesimNavigation`
``(def-process-module turtlesim-pen-control (desig) ...)``  :class:`TurtlesimPenControl`
``(with-process-modules-running (...) ...)``               ``with real_robot:``
``(pm-execute 'turtlesim-navigation desig)``               ``motion.perform()``
=========================================================  =================================
"""

import atexit
import math
from threading import Lock

from pycram.datastructures.enums import ExecutionType
from pycram.datastructures.world import World
from pycram.process_module import ManagerBase, ProcessModule, ProcessModuleManager
from pycram.process_modules.default_process_modules import DefaultManager
from pycram.ros import loginfo

ROBOT_NAME = 'turtlebot'


def _log(text, motion):
    loginfo(f'{text} invoked with motion designator `{motion}`.')


def turtle_pose_in_world():
    """(x, y, theta) of the TurtleBot in the world model."""
    from pycram.tf_transformations import euler_from_quaternion
    pose = World.robot.get_pose()
    o = pose.orientation
    return pose.position.x, pose.position.y, euler_from_quaternion([o.x, o.y, o.z, o.w])[2]


def set_turtle_pose_in_world(x, y, theta):
    from pycram.datastructures.pose import PoseStamped
    from pycram.tf_transformations import quaternion_from_euler
    World.robot.set_pose(PoseStamped.from_list([x, y, 0.0], list(quaternion_from_euler(0, 0, theta))))


class TurtlesimNavigation(ProcessModule):
    """Driving and moving in the world model: one second of driving, or straight to the goal."""

    def _execute(self, motion):
        _log('TurtleSim navigation (simulated)', motion)
        x, y, theta = turtle_pose_in_world()
        if motion.command == 'drive':          # the unicycle model, for one second
            v, w = motion.speed, motion.angle
            if abs(w) < 1e-9:
                x, y = x + v * math.cos(theta), y + v * math.sin(theta)
            else:
                x += v / w * (math.sin(theta + w) - math.sin(theta))
                y -= v / w * (math.cos(theta + w) - math.cos(theta))
                theta += w
            set_turtle_pose_in_world(x, y, theta)
            return True
        if motion.command == 'move':           # turn towards the goal and go there
            gx, gy = motion.goal[:2]
            set_turtle_pose_in_world(gx, gy, math.atan2(gy - y, gx - x))
            return True
        raise ValueError(f'turtlesim-navigation cannot execute {motion}')


class TurtlesimPenControl(ProcessModule):
    """The pen in the world model: remembered, since the world model draws nothing."""

    pen = None

    def _execute(self, motion):
        _log('TurtleSim pen control (simulated)', motion)
        TurtlesimPenControl.pen = (motion.r, motion.g, motion.b, motion.width, motion.off)
        return True


class _Real:
    turtle = None
    """The :class:`~control_turtlesim.Turtle`, created on first use."""

    @classmethod
    def get_turtle(cls):
        from cram_beginner_tutorial_pycram.control_turtlesim import Turtle
        if _Real.turtle is None:
            _Real.turtle = Turtle('turtle1')
        if not _Real.turtle.wait_for_pose():
            raise RuntimeError('no pose from turtlesim: run "ros2 run turtlesim turtlesim_node"')
        return _Real.turtle


class TurtlesimNavigationReal(ProcessModule):
    """Driving and moving turtlesim (the Lisp process module, calling ``move_to``)."""

    def _execute(self, motion):
        from cram_beginner_tutorial_pycram.simple_plans import move_to
        _log('TurtleSim navigation', motion)
        turtle = _Real.get_turtle()
        if motion.command == 'drive':
            turtle.send_vel_cmd(motion.speed, motion.angle)
            return True
        if motion.command == 'move':
            return move_to(turtle, motion.goal)
        raise ValueError(f'turtlesim-navigation cannot execute {motion}')


class TurtlesimPenControlReal(ProcessModule):
    """Calls turtlesim's set_pen service."""

    def _execute(self, motion):
        _log('TurtleSim pen control', motion)
        return _Real.get_turtle().call_set_pen(motion.r, motion.g, motion.b, motion.width,
                                               motion.off)


class TurtleManager(DefaultManager):
    """The turtle's process modules; PyCRAM uses them because the robot is the ``turtlebot``."""

    def __init__(self):
        ManagerBase.__init__(self, ROBOT_NAME)
        self._turtle_navigation_lock = Lock()
        self._pen_control_lock = Lock()

    def _choose(self, simulated, real, lock):
        if ProcessModuleManager.execution_type == ExecutionType.SIMULATED:
            return simulated(lock)
        if ProcessModuleManager.execution_type == ExecutionType.REAL:
            return real(lock)
        raise RuntimeError('perform motions inside "with simulated_robot:" or "with real_robot:"')

    def turtle_navigation(self):
        return self._choose(TurtlesimNavigation, TurtlesimNavigationReal,
                            self._turtle_navigation_lock)

    def pen_control(self):
        return self._choose(TurtlesimPenControl, TurtlesimPenControlReal, self._pen_control_lock)


def _stop_ros():
    """End PyCRAM's ROS thread and wait for it: Python aborts if it still runs at exit."""
    import threading
    import rclpy
    rclpy.try_shutdown()
    for thread in threading.enumerate():
        if thread.daemon and thread is not threading.current_thread():
            thread.join(timeout=2.0)


def make_world(gui=False):
    """World model with PyCRAM's TurtleBot where turtlesim starts its turtle; ``(world, robot)``."""
    from pycram.datastructures.enums import WorldMode
    from pycram.datastructures.pose import PoseStamped
    from pycram.world_concepts.world_object import Object
    from pycram.worlds.bullet_world import BulletWorld
    from pycrap.ontologies import Robot

    atexit.register(_stop_ros)
    world = BulletWorld(WorldMode.GUI if gui else WorldMode.DIRECT)
    try:
        robot = Object(ROBOT_NAME, Robot, 'turtlebot.urdf',
                       pose=PoseStamped.from_list([5.544, 5.544, 0]))
    except BaseException:
        world.exit()        # otherwise the world's thread keeps the program alive
        raise
    if not any(isinstance(m, TurtleManager) for m in ProcessModuleManager().available_pms):
        TurtleManager()
    return world, robot
