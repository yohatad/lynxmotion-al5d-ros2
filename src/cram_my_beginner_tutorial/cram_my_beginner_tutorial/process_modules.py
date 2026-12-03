"""Process modules for turtlesim (process-modules.lisp).

A process module is the bridge between a designator and the robot: it grounds the designator
and executes the result. Plans hand designators to a process module with ``pm_execute``;
a process module only accepts work while it is running.

=====================================================  ============================================
Lisp                                                   Python
=====================================================  ============================================
``(def-process-module turtlesim-navigation (desig))``  :class:`TurtlesimNavigation`
``(def-process-module turtlesim-pen-control ...)``     :class:`TurtlesimPenControl`
``(with-process-modules-running (pm ...) ...)``        ``with process_modules_running(pm, ...):``
``(pm-execute 'turtlesim-navigation desig)``           ``pm_execute('turtlesim-navigation', desig)``
``(top-level ...)`` + ``(drive speed angle)``          ``drive(turtle, speed, angle)``
=====================================================  ============================================
"""

import contextlib
import threading

from cram_my_beginner_tutorial.motion_designators import a_motion, reference
from cram_my_beginner_tutorial.simple_plans import move_to_dq


class ProcessModuleError(RuntimeError):
    """``pm-execute`` on a process module that is not running."""


class ProcessModule:
    """Base class: a named executor for designators."""

    name = None

    def __init__(self, turtle):
        self.turtle = turtle

    def execute(self, designator):
        raise NotImplementedError

    def _log(self, text, designator):
        self.turtle.node.get_logger().info(f'{text} invoked with motion designator `{designator}`.')


class TurtlesimNavigation(ProcessModule):
    """Executes ``driving`` and ``moving`` motion designators."""

    name = 'turtlesim-navigation'

    def execute(self, designator):
        self._log('TurtleSim navigation', designator)
        command, motion = reference(designator)
        if command == 'drive':
            self.turtle.send_vel_cmd(motion.speed, motion.angle)
            return True
        if command == 'move':
            # the Lisp process module called move-to, which the tutorial had renamed move-to-dq
            return move_to_dq(self.turtle, motion)
        raise ValueError(f'turtlesim-navigation cannot execute {command}')


class TurtlesimPenControl(ProcessModule):
    """Executes ``setting-pen`` motion designators."""

    name = 'turtlesim-pen-control'

    def execute(self, designator):
        self._log('TurtleSim pen control', designator)
        command, motion = reference(designator)
        if command != 'set-pen':
            raise ValueError(f'turtlesim-pen-control cannot execute {command}')
        return self.turtle.call_set_pen(motion.r, motion.g, motion.b, motion.width, motion.off)


_running = {}
_lock = threading.Lock()


@contextlib.contextmanager
def process_modules_running(*modules):
    """Make the process modules available to :func:`pm_execute` inside the block."""
    with _lock:
        for module in modules:
            _running[module.name] = module
    try:
        yield
    finally:
        with _lock:
            for module in modules:
                if _running.get(module.name) is module:
                    del _running[module.name]


def pm_execute(name, designator):
    """Hand ``designator`` to the running process module called ``name``."""
    with _lock:
        module = _running.get(name)
    if module is None:
        raise ProcessModuleError(f'process module {name} is not running')
    return module.execute(designator)


def drive(turtle, speed, angle):
    """Send one driving motion through the navigation process module (``drive`` in Lisp)."""
    with process_modules_running(TurtlesimNavigation(turtle)):
        trajectory = a_motion(type='driving', speed=speed, angle=angle)
        return pm_execute('turtlesim-navigation', trajectory)


def move(turtle, x, y):
    """Drive to ``(x, y)`` through the navigation process module."""
    with process_modules_running(TurtlesimNavigation(turtle)):
        return pm_execute('turtlesim-navigation', a_motion(type='moving', goal=(x, y, 0.0)))


def set_pen(turtle, **pen):
    """Change the pen, e.g. ``set_pen(turtle, r=255, g=0, b=0, width=3)`` or ``off=1``."""
    with process_modules_running(TurtlesimPenControl(turtle)):
        return pm_execute('turtlesim-pen-control', a_motion(type='setting-pen', **pen))
