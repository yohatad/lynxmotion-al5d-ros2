"""Motion designators and their grounding (motion-designators.lisp).

A designator describes *what* to do with key-value pairs; grounding turns it into a concrete
command. In the Lisp tutorial grounding is a Prolog fact group of ``motion-grounding`` rules;
here every rule is a function that returns ``(command, motion)`` or ``None`` when it does not
apply. As in Prolog, the rules are tried in order and the first solution wins.

=================================================  ==================================================
Lisp                                               Python
=================================================  ==================================================
``(desig:a motion (type driving) (speed 1) ...)``  ``a_motion(type='driving', speed=1, ...)``
``(reference designator)``                         ``reference(designator)``
``(def-fact-group turtle-motion-designators ...)``  ``GROUNDING_RULES``
``(defstruct turtle-motion speed angle)``          :class:`TurtleMotion`
``(defstruct pen-motion (r 255) ...)``             :class:`PenMotion`
=================================================  ==================================================
"""

from dataclasses import dataclass


class DesignatorError(Exception):
    """No grounding rule matches the designator (``desig:designator-error`` in Lisp)."""


@dataclass(frozen=True)
class MotionDesignator:
    """``(a motion (key value) ...)``: a description of a motion."""

    properties: tuple
    """The ``(key, value)`` pairs, in the order they were given."""

    def get(self, key):
        """``desig-prop``: the value of ``key`` or ``None``."""
        for name, value in self.properties:
            if name == key:
                return value
        return None

    def has(self, key):
        return any(name == key for name, _ in self.properties)

    def __str__(self):
        pairs = ' '.join(f'({k} {v})' for k, v in self.properties)
        return f'(a motion {pairs})'


def a_motion(**properties):
    """Build a motion designator, e.g. ``a_motion(type='driving', speed=1.0, angle=0.5)``."""
    return MotionDesignator(tuple(properties.items()))


@dataclass
class TurtleMotion:
    """Velocities for driving: ``speed`` (m/s) and ``angle`` (rad/s)."""

    speed: float = 0.0
    angle: float = 0.0


@dataclass
class PenMotion:
    """Arguments of the set_pen service; defaults as in the Lisp struct."""

    r: int = 255
    g: int = 255
    b: int = 255
    width: int = 1
    off: int = 0


# --- turtle-motion-designators ----------------------------------------------------------------

def _drive_speed_and_angle(d):
    if d.get('type') == 'driving' and d.has('speed') and d.has('angle'):
        return 'drive', TurtleMotion(speed=d.get('speed'), angle=d.get('angle'))


def _drive_speed(d):
    # In the Lisp version the missing angle stayed nil and send-vel-cmd failed; it is 0 here.
    if d.get('type') == 'driving' and d.has('speed'):
        return 'drive', TurtleMotion(speed=d.get('speed'))


def _turn(d):
    if d.get('type') == 'driving' and d.has('angle'):
        return 'drive', TurtleMotion(angle=d.get('angle'))


def _move(d):
    if d.get('type') == 'moving' and d.has('goal'):
        x, y, z = (tuple(d.get('goal')) + (0.0, 0.0, 0.0))[:3]
        return 'move', (float(x), float(y), float(z))


# --- turtle-pen-motion-designators ------------------------------------------------------------

def _pen_full(d):
    keys = ('r', 'g', 'b', 'width', 'off')
    if d.get('type') == 'setting-pen' and all(d.has(k) for k in keys):
        return 'set-pen', PenMotion(*(d.get(k) for k in keys))


def _pen_colour_and_width(d):
    keys = ('r', 'g', 'b', 'width')
    if d.get('type') == 'setting-pen' and all(d.has(k) for k in keys):
        return 'set-pen', PenMotion(*(d.get(k) for k in keys), off=0)


def _pen_on_off(d):
    if d.get('type') == 'setting-pen' and d.has('off'):
        return 'set-pen', PenMotion(off=d.get('off'))


GROUNDING_RULES = [
    _drive_speed_and_angle, _drive_speed, _turn, _move,
    _pen_full, _pen_colour_and_width, _pen_on_off,
]
"""The ``motion-grounding`` rules, in the order of the Lisp fact groups."""


def reference(designator):
    """Ground ``designator``: return ``(command, motion)`` of the first matching rule."""
    for rule in GROUNDING_RULES:
        solution = rule(designator)
        if solution is not None:
            return solution
    raise DesignatorError(f'cannot ground {designator}')
