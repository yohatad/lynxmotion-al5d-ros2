"""Motion designators of the turtle (motion-designators.lisp of the Lisp tutorial).

In Lisp a motion designator was a list of properties, and Prolog rules (``motion-grounding``)
turned it into a command: ``(a motion (type driving) (speed 1) (angle 0.5))`` became
``(drive #<turtle-motion>)``. In PyCRAM a motion designator is a dataclass: the class is the
type, the fields are the properties, defaults fill in what a rule left open, and ``command``
names the grounded command the process module executes.

==================================================  =========================================
Lisp                                                Python
==================================================  =========================================
``(a motion (type driving) (speed s) (angle a))``   ``DrivingMotion(speed=s, angle=a)``
``(a motion (type driving) (speed s))``             ``DrivingMotion(speed=s)`` (angle 0)
``(a motion (type moving) (goal (x y z)))``         ``MovingMotion(goal=(x, y))``
``(a motion (type setting-pen) (r ..) (off ..))``   ``SettingPenMotion(r=.., off=..)``
``(exe:perform designator)``                        ``motion.perform()``
==================================================  =========================================
"""

from dataclasses import dataclass

from pycram.plan import with_plan
from pycram.process_module import ProcessModuleManager
from pycram.robot_plans.motions.base import BaseMotion


def _manager():
    return ProcessModuleManager().get_manager()


@with_plan
@dataclass
class DrivingMotion(BaseMotion):
    """Drive with ``speed`` m/s and turn with ``angle`` rad/s for one second."""

    speed: float = 0.0
    angle: float = 0.0
    command = 'drive'

    def perform(self):
        return _manager().turtle_navigation().execute(self)


@with_plan
@dataclass
class MovingMotion(BaseMotion):
    """Go to ``goal`` = (x, y) in turtlesim coordinates (m)."""

    goal: tuple
    command = 'move'

    def perform(self):
        return _manager().turtle_navigation().execute(self)


@with_plan
@dataclass
class SettingPenMotion(BaseMotion):
    """Change the pen: colour, width, and ``off`` = 1 to stop drawing."""

    r: int = 255
    g: int = 255
    b: int = 255
    width: int = 1
    off: int = 0
    command = 'set-pen'

    def perform(self):
        return _manager().pen_control().execute(self)
