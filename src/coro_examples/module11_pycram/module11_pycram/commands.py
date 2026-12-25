"""Commands in words: say what the AL5D should do with the bricks, and PyCRAM plans and does it.

    module11-pycram command --real                  # Gazebo: type commands at the prompt
    module11-pycram command --real --say "setup" --say "put red on blue"
    module11-pycram command --real --see            # the bricks seen by the overhead camera
    module11-pycram command --gui                   # the world model only, in PyBullet's window

Every sentence becomes designators, the way a CRAM plan describes a task, and the plan is
performed: with ``real_robot`` in Gazebo, with ``simulated_robot`` in the world model.

======================================  ======================================================
You type                                Plan
======================================  ======================================================
``move red to 60 175``                  ``TransportAction(red, brick_pose(0.060, 0.175))``
``put red on blue``                     ``TransportAction(red, <on top of blue's stack>)``
``put red left of blue``                ``TransportAction(red, <45 mm left of blue>)``
``move red right 30``                   ``TransportAction(red, <30 mm to the right>)``
``turn red 45``                         ``TransportAction(red, <same place, turned 45 deg>)``
``put red on the table``                ``TransportAction(red, FreeLocation(...))``
``stack red green blue``                ``SequentialPlan`` of transports onto ``red``
``swap red and green``                  ``SequentialPlan`` through a ``FreeLocation``
``unstack``                             every brick standing on another to a ``FreeLocation``
``home``                                ``GoHomeAction``
``add red at -60 160``, ``remove red``  a brick more or less (no plan: the simulator does it)
``setup``, ``clear``, ``list``, ``help``, ``quit``
======================================  ======================================================

The program knows these phrases and their usual variants: *the*, *brick*, *please* are ignored,
*onto* and *on top of* mean *on*, *to the left of* means *left* and so on. Anything else gets an
explanation and nothing moves. It all runs on this computer: no sentence is sent anywhere.

Before every command the bricks are looked up in the simulator: the pose Gazebo reports for each
brick on ``/lynxmotion_al5d/<name>/pose``, or the objects of the world model. A brick's colour is
taken from its name (``red``, ``green2``, ...), as the bricks added here are named; any other brick
is called by its name (``move brick1 to 0 200``). With ``--see`` the bricks are seen instead: the arm
turns aside, the overhead camera looks, and a belief state keeps what the camera cannot see (the
bricks under the top one of a stack); see :mod:`module11_pycram.perception`.

Every transport is checked, the CRAM way: the gripper feels whether it holds the brick after the
lift and over the destination (:class:`~module11_pycram.action_designators.GraspFailed`,
:class:`~module11_pycram.action_designators.BrickSlipped`), and after the place the bricks are
looked at again (``BrickMisplaced``). A failed transport is tried again from where the brick is
now, up to :data:`ATTEMPTS` times, with the grasp moved along the brick if it missed the same brick
twice; when the stack under the destination has gone (``TowerFell``) the command is planned anew
once. The failures are in :mod:`module11_pycram.action_designators`.

Positions are in millimetres (``cm`` after a number for centimetres), angles in degrees.
Directions are seen from the arm, which stands at the origin and looks along +y: *right* is +x,
*behind* or *further* is +y, *in front of* or *closer* is -y.
"""

import math
import re
import time
from dataclasses import dataclass, field, replace

COLOURS = ('red', 'green', 'blue')
#: Colour of the bricks in the world model (RGBA)
RGBA = {'red': (0.8, 0.1, 0.1, 1.0), 'green': (0.1, 0.6, 0.1, 1.0), 'blue': (0.1, 0.2, 0.9, 1.0),
        None: (0.6, 0.6, 0.6, 1.0)}
#: Height of a brick (m): the collision box of the simulated brick
BRICK_HEIGHT = 0.0096
#: Distance (m) between the centres of two bricks put side by side
SIDE_BY_SIDE = 0.045
#: Least distance (m) between the centres of two bricks next to each other on the table
CLEARANCE = 0.035
#: Bricks whose centres are this close (m) in x and y stand on one another
SAME_STACK = 0.012
#: How far ``move red left`` moves without a number (mm)
DEFAULT_STEP = 40.0
#: Orientation (degrees) of a brick added without one: its long side along y
DEFAULT_THETA = 90.0
#: The bricks of ``setup``: colour, x and y (mm), angle (degrees)
SETUP = (('red', -60.0, 160.0, 90.0), ('green', 0.0, 160.0, 90.0), ('blue', 60.0, 160.0, 90.0))
#: A brick ending further than this (m) from where the plan put it is reported
LANDING_TOLERANCE = 0.008
#: How often a transport is tried before the command gives up
ATTEMPTS = 3
#: Where along its long side (m) the brick is grasped in the first, second, third attempt
GRASP_OFFSETS = (0.0, 0.006, -0.006)
#: Prefix of the bricks' names in the world model (the tutorial's tests clear objects named brick*)
WORLD_PREFIX = 'brick_'

#: Unit vector (x, y) of each direction, seen from the arm
DIRECTIONS = {
    'left': (-1.0, 0.0), 'right': (1.0, 0.0),
    'behind': (0.0, 1.0), 'further': (0.0, 1.0), 'forward': (0.0, 1.0), 'forwards': (0.0, 1.0),
    'away': (0.0, 1.0),
    'front': (0.0, -1.0), 'closer': (0.0, -1.0), 'back': (0.0, -1.0), 'backward': (0.0, -1.0),
    'backwards': (0.0, -1.0),
    'next': None,       # next to: on the right, or else on the left, behind, in front
}
#: The sides tried for "next to", in order
NEXT_TO = ('right', 'left', 'behind', 'front')

HELP = """Commands (positions in mm, angles in degrees, seen from the arm):
  move red to 60 175 [turned 45]     put red on blue          put red left of blue
  put red right of / behind / in front of / next to blue    move red right 30
  turn red 45      put red on the table      stack red green blue [at 0 200]
  swap red and green      unstack [red]      home
  add red at -60 160 [turned 0]      remove red      setup      clear      list      quit"""


class NotUnderstood(ValueError):
    """The sentence is none of the commands; the message says what was expected."""


class Refused(ValueError):
    """The command is understood but cannot be done as the bricks lie; the message says why."""


# ------------------------------------------------------------------------------------ parsing

@dataclass
class Command:
    """A parsed sentence. Positions in mm, angles in degrees, as typed."""

    kind: str
    bricks: list = field(default_factory=list)
    x: float = None
    y: float = None
    theta: float = None
    direction: str = None
    distance: float = None
    colour: str = None


_PHRASES = (
    ('on top of', 'on'), ('onto', 'on'), ('on to', 'on'), ('upon', 'on'),
    ('to the left of', 'left'), ('to the left', 'left'), ('left of', 'left'),
    ('to the right of', 'right'), ('to the right', 'right'), ('right of', 'right'),
    ('in front of', 'front'), ('in front', 'front'), ('in the front', 'front'),
    ('next to', 'next'), ('beside', 'next'), ('besides', 'next'), ('by the side of', 'next'),
    ('turned by', 'turned'), ('rotated by', 'turned'), ('at an angle of', 'turned'),
    ('pick up', 'pick'), ('go home', 'home'), ('go to home', 'home'), ('move home', 'home'),
    ('what is', 'list'), ('where are', 'list'), ('where is', 'list'),
    ('set up', 'setup'), ('take away', 'remove'), ('get rid of', 'remove'),
    ('millimetres', 'mm'), ('millimeters', 'mm'), ('centimetres', 'cm'), ('centimeters', 'cm'),
)
_FILLER = {'the', 'a', 'an', 'please', 'brick', 'bricks', 'block', 'blocks', 'cube', 'one', 'ones',
           'lego', 'piece', 'can', 'you', 'could', 'would', 'now', 'then', 'it', 'up', 'down',
           'position', 'location', 'spot', 'point', 'coordinates', 'and', 'with', 'by', 'to', 'at',
           'of', 'x', 'y', 'mm', 'is', 'are', 'stand', 'standing', 'lying', 'all', 'everything',
           'so', 'that', 'too', 'also', 'i', 'want', 'like', 'robot', 'arm'}
_DEGREES = {'degrees', 'degree', 'deg'}
_NUMBER = re.compile(r'[-+]?\d+(\.\d+)?')

_VERBS_MOVE = {'move', 'put', 'place', 'bring', 'take', 'set', 'carry', 'pick', 'push', 'slide',
               'shift', 'drop', 'grab', 'lay', 'transport', 'get', 'go', 'lift'}
_VERBS_ADD = {'add', 'spawn', 'create', 'new', 'insert'}
_VERBS_REMOVE = {'remove', 'delete', 'kill', 'discard'}
_VERBS_STACK = {'stack', 'build', 'tower', 'pile'}
_VERBS_TURN = {'turn', 'rotate', 'spin', 'twist'}
_VERBS_SWAP = {'swap', 'exchange', 'switch', 'interchange'}


def words_of(text):
    """The words of ``text`` that matter: lower case, phrases replaced, filler words left out.

    Kept for commands: ``all`` and ``everything`` are dropped here, so the callers look at the
    raw words for them.
    """
    t = text.lower().replace('°', ' degrees ')
    t = re.sub(r'(?<!\d)\.|\.(?!\d)', ' ', t)               # full stops, not decimal points
    t = re.sub(r'[,;:!?()\[\]{}"\'`]', ' ', t)
    t = re.sub(r'(\d)(mm|cm|deg|degrees)\b', r'\1 \2', t)
    t = ' '.join(t.split())
    for phrase, word in _PHRASES:
        t = re.sub(rf'\b{re.escape(phrase)}\b', word, t)
    return t.split()


def _meaningful(words):
    return [w for w in words if w not in _FILLER]


def is_brick_word(word, names=()):
    """Whether ``word`` can name a brick: a colour, a known name or a name like ``brick3``, ``red2``."""
    return (word in COLOURS or word in names
            or re.fullmatch(r'(red|green|blue|brick)\d+', word) is not None)


def _numbers(words):
    """The numbers in ``words``: positions (mm; ``cm`` after a number multiplies it by 10) and the
    angle (degrees), which is a number after *turned* / *angle* or before *degrees*."""
    positions, angle = [], None
    for i, word in enumerate(words):
        if not _NUMBER.fullmatch(word):
            continue
        value = float(word)
        after = words[i + 1] if i + 1 < len(words) else ''
        before = words[i - 1] if i > 0 else ''
        if after in _DEGREES or before in ('turned', 'angle', 'rotated', 'facing'):
            angle = value
        else:
            positions.append(value * (10.0 if after == 'cm' else 1.0))
    return positions, angle


def parse(text, names=()):
    """Turn a sentence into a :class:`Command`.

    :param names: names of the bricks there are, so that they can be named too
    :raises NotUnderstood: the sentence is not a command; the message gives an example
    """
    raw = words_of(text)
    everything = bool({'all', 'everything'} & set(raw))
    words = _meaningful(raw)
    if not words:
        raise NotUnderstood('Say what the arm should do; "help" lists the commands.')
    verb, rest = words[0], words[1:]
    positions, angle = _numbers(rest)
    bricks = [w for w in rest if is_brick_word(w, names)]

    if verb in ('help', 'commands', 'h'):
        return Command('help')
    if verb in ('quit', 'exit', 'bye', 'q', 'goodbye'):
        return Command('quit')
    if verb in ('list', 'show', 'status', 'look', 'which', 'bricks', 'scene', 'where'):
        return Command('list')
    if verb in ('home', 'rest', 'park'):
        return Command('home')
    if verb in ('setup', 'reset'):
        return Command('setup')
    if verb == 'clear' or (verb in _VERBS_REMOVE and everything and not bricks):
        return Command('clear')
    if verb == 'unstack':
        return Command('unstack', bricks=bricks[:1])
    if verb in _VERBS_ADD:
        colour = next((w for w in rest if w in COLOURS), None)
        if colour is None or len(positions) < 2:
            raise NotUnderstood('Say the colour and where, e.g. "add red at -60 160".')
        if angle is None and len(positions) > 2:
            angle = positions[2]
        return Command('add', colour=colour, x=positions[0], y=positions[1],
                       theta=DEFAULT_THETA if angle is None else angle)
    if verb in _VERBS_REMOVE:
        if not bricks:
            raise NotUnderstood('Which brick? E.g. "remove red", or "clear" for all of them.')
        return Command('remove', bricks=bricks[:1])
    if verb in _VERBS_SWAP:
        if len(bricks) != 2:
            raise NotUnderstood('Name the two bricks, e.g. "swap red and green".')
        return Command('swap', bricks=bricks)
    if verb in _VERBS_TURN:
        if not bricks:
            raise NotUnderstood('Which brick? E.g. "turn red 45".')
        if angle is None:
            angle = positions[0] if positions else 90.0
        return Command('turn', bricks=bricks[:1], theta=angle)
    if verb in _VERBS_STACK:
        if len(bricks) == 2 and 'on' in rest:
            return Command('put_on', bricks=bricks)
        command = Command('stack', bricks=bricks)
        if len(positions) >= 2:
            command.x, command.y = positions[:2]
        return command

    if verb in _VERBS_MOVE or is_brick_word(verb, names):
        if verb not in _VERBS_MOVE:             # "red on blue"
            rest = words
        index = next((i for i, w in enumerate(rest) if is_brick_word(w, names)), None)
        if index is None:
            raise NotUnderstood('Which brick? Name it by its colour, e.g. "move red to 60 175".')
        moved, tail = rest[index], rest[index + 1:]
        positions, angle = _numbers(tail)
        others = [w for w in tail if is_brick_word(w, names)]
        if 'on' in tail and others:
            return Command('put_on', bricks=[moved, others[0]])
        direction = next((w for w in tail if w in DIRECTIONS), None)
        if direction is not None:
            if others:
                return Command('beside', bricks=[moved, others[0]], direction=direction)
            if direction == 'next':
                raise NotUnderstood('Next to which brick? E.g. "put red next to blue".')
            return Command('shift', bricks=[moved], direction=direction,
                           distance=positions[0] if positions else DEFAULT_STEP)
        if len(positions) >= 2:
            if angle is None and len(positions) > 2:
                angle = positions[2]
            return Command('move', bricks=[moved], x=positions[0], y=positions[1], theta=angle)
        if 'table' in tail:
            return Command('to_table', bricks=[moved])
        raise NotUnderstood('Where to? E.g. "move red to 60 175", "put red on blue" or '
                            '"put red left of blue".')
    raise NotUnderstood(f'I do not know what to do with "{text.strip()}"; "help" lists the commands.')


# ------------------------------------------------------------------------------------- bricks

@dataclass(frozen=True)
class Brick:
    """A brick on the table: centre (x, y) and bottom z in metres, long side along ``theta`` (rad)."""

    name: str
    x: float
    y: float
    z: float = 0.0
    theta: float = 0.0
    flat: bool = True       # lies on its bottom (and can be grasped from above)

    @property
    def colour(self):
        return colour_of(self.name)

    def pose(self):
        from module11_pycram.action_designators import brick_pose
        return brick_pose(self.x, self.y, self.z, self.theta)


def colour_of(name):
    """The colour a brick's name starts with, or None."""
    return next((c for c in COLOURS if name.startswith(c)), None)


def _distance(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)


def below(brick, bricks):
    """The brick that ``brick`` stands on, or None."""
    under = [b for b in bricks.values() if b.name != brick.name and _distance(b, brick) < SAME_STACK
             and abs(b.z + BRICK_HEIGHT - brick.z) < BRICK_HEIGHT / 2]
    return under[0] if under else None


def above_of(brick, bricks):
    """The bricks standing on ``brick`` (directly or higher up), lowest first."""
    return sorted((b for b in bricks.values() if b.name != brick.name
                   and _distance(b, brick) < SAME_STACK and b.z > brick.z + BRICK_HEIGHT / 2),
                  key=lambda b: b.z)


def stack_top(x, y, bricks, without=()):
    """Height (m) of the highest surface at (x, y): the top of the stack there, or the table."""
    spot = Brick('', x, y)
    tops = [b.z + BRICK_HEIGHT for b in bricks.values()
            if b.name not in without and _distance(b, spot) < SAME_STACK]
    return max(tops, default=0.0)


def describe(brick, bricks):
    """Where ``brick`` is, in words."""
    return f'{brick.name} at {place_of(brick, bricks)}'


def place_of(brick, bricks):
    """Where ``brick`` is, in words, without its name."""
    text = f'({_mm(brick.x)}, {_mm(brick.y)}) mm, turned {round(math.degrees(_half_turn(brick.theta))) + 0} deg'
    under = below(brick, bricks)
    if under is not None:
        text += f', on {under.name}'
    elif brick.z > BRICK_HEIGHT / 2:
        text += f', {brick.z * 1000:.1f} mm up'
    return text


def _half_turn(theta):
    """``theta`` in (-90, 90] degrees (in rad): a brick turned by 180 degrees looks the same.

    Gazebo reports the yaw as a 32-bit float, so -90 degrees is taken within 0.1 degrees.
    """
    t = math.remainder(theta, math.pi)
    return math.pi / 2 if t < -math.pi / 2 + math.radians(0.1) else t


def _mm(metres):
    """Metres as whole millimetres, without a minus sign on 0."""
    return round(metres * 1000.0) + 0


# -------------------------------------------------------------------------------------- scenes

class WorldScene:
    """The bricks of PyCRAM's world model; plans run with ``simulated_robot``."""

    real = False

    def __init__(self, world):
        self.world = world

    def bricks(self):
        found = {}
        for obj in self.world.objects:
            if not obj.name.startswith(WORLD_PREFIX):
                continue
            p, q = obj.get_position(), obj.get_orientation_as_list()
            name = obj.name[len(WORLD_PREFIX):]
            found[name] = Brick(name, p.x, p.y, p.z - BRICK_HEIGHT / 2, _yaw(q))
        return found

    def add(self, name, colour, x, y, theta):
        from module11_pycram.robot import spawn_brick
        spawn_brick(x, y, 0.0, theta, name=WORLD_PREFIX + name, color=RGBA[colour])

    def remove(self, name):
        for obj in list(self.world.objects):
            if obj.name == WORLD_PREFIX + name:
                obj.remove()

    def perform(self, plan):
        from pycram.process_module import simulated_robot
        with simulated_robot:
            plan.perform()

    def settle(self):
        pass

    def observe(self):
        """Look at the bricks again; returns what changed, in words (nothing: the world model knows)."""
        return []

    def believe(self, brick):
        """The arm has put ``brick`` there (the world model moved it already)."""


class SceneError(RuntimeError):
    """The simulator does not answer."""


class GazeboScene:
    """The bricks of Gazebo; plans run with ``real_robot``. The world model follows Gazebo.

    The poses come from the topics ``/lynxmotion_al5d/<name>/pose`` that the simulator publishes
    ten times a second for every brick; a brick whose pose stops coming has been removed.
    """

    real = True
    NS = '/lynxmotion_al5d'
    #: A brick whose pose has not come for this long (s) is gone
    STALE = 1.0

    def __init__(self, world, node=None):
        from lynxmotion_al5d_description.srv import KillBrick, SpawnBrick
        if node is None:
            from pycram.ros import node
        self.world = world
        self.node = node
        self._poses = {}
        self._subscriptions = {}
        self._spawn = node.create_client(SpawnBrick, f'{self.NS}/spawn_brick')
        self._kill = node.create_client(KillBrick, f'{self.NS}/kill_brick')

    def wait_for_simulator(self, timeout=20.0):
        if not self._spawn.wait_for_service(timeout_sec=timeout):
            raise SceneError('No simulator answers. Start it first, in another terminal and in the same '
                             'ROS domain:\n  ros2 launch lynxmotion_al5d_description sim.launch.py')
        deadline = time.monotonic() + 2.0       # let the poses of the bricks there come in
        while time.monotonic() < deadline:
            self._discover()
            time.sleep(0.2)

    def _discover(self):
        from lynxmotion_al5d_description.msg import Pose
        pattern = re.compile(rf'{self.NS}/([^/]+)/pose')
        for topic, types in self.node.get_topic_names_and_types():
            match = pattern.fullmatch(topic)
            if (match and 'lynxmotion_al5d_description/msg/Pose' in types
                    and match.group(1) not in self._subscriptions):
                name = match.group(1)
                self._subscriptions[name] = self.node.create_subscription(
                    Pose, topic, lambda message, name=name: self._on_pose(name, message), 10)

    def _on_pose(self, name, message):
        p, o = message.position, message.orientation
        flat = abs(o.roll) < 0.35 and abs(o.pitch) < 0.35
        self._poses[name] = (time.monotonic(), Brick(name, p.x, p.y, p.z, o.yaw, flat))

    def truth(self):
        """The bricks as Gazebo has them (its pose topics)."""
        self._discover()
        now = time.monotonic()
        return {name: brick for name, (stamp, brick) in self._poses.items() if now - stamp < self.STALE}

    def bricks(self):
        return self.truth()

    def observe(self):
        return []

    def believe(self, brick):
        pass

    def _call(self, client, request, timeout=15.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise SceneError('the simulator does not answer')
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                raise SceneError('the simulator did not answer in time')
            time.sleep(0.02)
        return future.result()

    def _wait(self, condition, what, timeout=6.0):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise SceneError(f'{what} did not happen in the simulator')
            time.sleep(0.1)

    def add(self, name, colour, x, y, theta):
        from lynxmotion_al5d_description.srv import SpawnBrick
        request = SpawnBrick.Request(color=colour, name=name)
        request.pose.position.x, request.pose.position.y, request.pose.position.z = x, y, 0.0
        request.pose.orientation.yaw = float(theta)
        answer = self._call(self._spawn, request)
        if not answer.success:
            raise Refused(f'the simulator did not add the brick: {answer.message}')
        self._wait(lambda: name in self.truth(), f'adding {name}')
        self.settle()

    def remove(self, name):
        from lynxmotion_al5d_description.srv import KillBrick
        answer = self._call(self._kill, KillBrick.Request(name=name))
        if not answer.result:
            raise Refused(f'the simulator did not remove {name}: {answer.message}')
        self._poses.pop(name, None)
        self._wait(lambda: name not in self.truth(), f'removing {name}', timeout=4.0)

    def perform(self, plan):
        from pycram.process_module import real_robot
        sync_world(self.world, self.bricks())
        with real_robot:
            plan.perform()

    def settle(self, seconds=1.0):
        """Wait for the bricks to come to rest and their new poses to arrive."""
        time.sleep(seconds)
        sync_world(self.world, self.bricks())


class SeeingScene(GazeboScene):
    """Gazebo, with the bricks *seen* by the overhead camera instead of read from Gazebo.

    :meth:`observe` turns the arm aside (:class:`~module11_pycram.action_designators.ParkAction`),
    takes a fresh image and corrects the belief state with it
    (:func:`~module11_pycram.perception.update`); :meth:`believe` records what the arm did.
    Adding and removing bricks is still the simulator's business, by Gazebo's names.
    """

    #: Images to wait for after the arm has stopped (the first may show it still moving)
    FRESH_IMAGES = 2

    def __init__(self, world, node=None):
        from sensor_msgs.msg import Image
        from module11_pycram.perception import CAMERA_TOPIC, CameraModel
        super().__init__(world, node)
        self.camera = CameraModel()
        self.belief = {}
        self._image, self._image_count = None, 0
        self._image_subscription = self.node.create_subscription(Image, CAMERA_TOPIC, self._on_image, 2)

    def _on_image(self, message):
        self._image, self._image_count = message, self._image_count + 1

    def wait_for_simulator(self, timeout=20.0):
        super().wait_for_simulator(timeout)
        self._wait(lambda: self._image is not None, 'an image from the overhead camera', timeout=timeout)

    def _fresh_image(self, timeout=15.0):
        import numpy as np
        start = self._image_count
        self._wait(lambda: self._image_count >= start + self.FRESH_IMAGES, 'a new camera image', timeout)
        m = self._image
        return np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]

    def bricks(self):
        return dict(self.belief)

    def observe(self):
        from pycram.process_module import real_robot
        from module11_pycram.action_designators import ParkAction
        from module11_pycram.perception import detect, update
        sync_world(self.world, self.belief)
        with real_robot:
            ParkAction.description().perform()
        seen = detect(self._fresh_image(), self.camera)
        self.belief, notes = update(self.belief, seen, self.camera, Brick, colour_of)
        sync_world(self.world, self.belief)
        return notes

    def believe(self, brick):
        self.belief[brick.name] = brick

    def _gazebo_name(self, brick):
        """Gazebo's name of the brick the belief calls ``brick``: the nearest one in Gazebo."""
        truth = self.truth()
        if brick.name in truth and _distance(truth[brick.name], brick) < 0.03:
            return brick.name
        near = [b for b in truth.values() if _distance(b, brick) < 0.03]
        return min(near, key=lambda b: _distance(b, brick) + abs(b.z - brick.z)).name if near else None

    def add(self, name, colour, x, y, theta):
        gazebo_name, n = name, 2
        while gazebo_name in self.truth():
            gazebo_name, n = f'{name}_{n}', n + 1
        super().add(gazebo_name, colour, x, y, theta)
        self.belief[name] = Brick(name, x, y, 0.0, theta)

    def remove(self, name):
        brick = self.belief.pop(name, None)
        gazebo_name = self._gazebo_name(brick) if brick is not None else None
        if gazebo_name is not None:
            super().remove(gazebo_name)

    def perform(self, plan):
        from pycram.process_module import real_robot
        sync_world(self.world, self.belief)
        with real_robot:
            plan.perform()

    def settle(self, seconds=0.5):
        time.sleep(seconds)


def _yaw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def sync_world(world, bricks):
    """Make the bricks of the world model those of ``bricks`` (Gazebo's), where Gazebo has them."""
    from pycram.datastructures.pose import PoseStamped
    from pycram.tf_transformations import quaternion_from_euler
    from pycram.datastructures.world import World
    from module11_pycram.robot import spawn_brick

    World.robot.detach_all()
    objects = {obj.name[len(WORLD_PREFIX):]: obj for obj in world.objects
               if obj.name.startswith(WORLD_PREFIX)}
    for name, obj in objects.items():
        if name not in bricks:
            obj.remove()
    for name, brick in bricks.items():
        if name in objects:
            objects[name].set_pose(PoseStamped.from_list(
                [brick.x, brick.y, brick.z + BRICK_HEIGHT / 2],
                list(quaternion_from_euler(0.0, 0.0, brick.theta))))
        else:
            spawn_brick(brick.x, brick.y, brick.z, brick.theta, name=WORLD_PREFIX + name,
                        color=RGBA[brick.colour])


# ----------------------------------------------------------------------------------- commander

@dataclass(frozen=True)
class Move:
    """One transport of a plan: the brick as it lies before, and where it goes."""

    brick: Brick
    to: Brick


class Commander:
    """Turns sentences into plans, checks them against the bricks and has them performed.

    :param scene: :class:`GazeboScene` or :class:`WorldScene`
    :param say: where the answers go (``print``)
    :param tree: print the plan tree with the status of every node after each plan
    """

    def __init__(self, scene, say=print, tree=False):
        self.scene = scene
        self.say = say
        self.tree = tree

    # -- the loop ----------------------------------------------------------------------------

    def handle(self, text):
        """Carry out one sentence. :return: ``'ok'``, ``'failed'`` or ``'quit'``"""
        from pycram.failures import PlanFailure
        from module11_pycram.action_designators import TowerFell
        if not text.strip():
            return 'ok'
        bricks = self.scene.bricks()
        try:
            command = parse(text, names=set(bricks))
            if command.kind == 'quit':
                return 'quit'
            if command.kind != 'help':
                self._observe()
            for attempt in (1, 2):
                try:
                    getattr(self, f'_do_{command.kind}')(command, self.scene.bricks())
                    break
                except TowerFell as fell:         # the plan was made for bricks that have moved
                    if attempt == 2:
                        raise
                    self.say(f'  {fell}: looking again and planning anew')
                    self._observe()
            return 'ok'
        except (NotUnderstood, Refused, SceneError) as reason:
            self.say(f'  {reason}')
        except PlanFailure as failure:
            self.say(f'  The plan failed: {failure}')
        except RuntimeError as error:            # no arm (ArmNotFound) and the like
            self.say(f'  {error}')
        return 'failed'

    def _observe(self):
        for note in self.scene.observe():
            self.say(f'  (seen: {note})')

    # -- looking things up -------------------------------------------------------------------

    def _brick(self, word, bricks, free=True):
        """The brick ``word`` names; of several bricks of that colour the one with none on top."""
        if word in bricks:
            return bricks[word]
        same = sorted((b for b in bricks.values() if b.colour == word), key=lambda b: b.name)
        if not same:
            there = ', '.join(sorted(bricks)) or 'none'
            raise Refused(f'There is no {word} brick (bricks: {there}). "add {word} at X Y" puts one there.'
                          if word in COLOURS else f'There is no brick called {word} (bricks: {there}).')
        if free:
            uncovered = [b for b in same if not above_of(b, bricks)]
            same = uncovered or same
        return same[0]

    @staticmethod
    def _uncovered(brick, bricks):
        if not brick.flat:
            raise Refused(f'{brick.name} does not lie flat: the gripper cannot take it from above.')
        on_top = above_of(brick, bricks)
        if on_top:
            names = ' and '.join(b.name for b in on_top)
            raise Refused(f'{brick.name} has {names} on top of it: move that first, or say "unstack".')

    def _place_at(self, x, y, theta, bricks, moving, on_stack=True):
        """Where a brick put at (x, y) ends: on the table, or on a stack standing right there.

        :param on_stack: whether it may go on a brick standing at (x, y); otherwise that brick
            is in the way
        """
        spot = Brick(moving.name, x, y, 0.0, theta)
        others = {n: b for n, b in bricks.items() if n != moving.name}
        for other in others.values():
            d = _distance(other, spot)
            if (SAME_STACK if on_stack else 0.0) <= d < CLEARANCE:
                raise Refused(f'{other.name} is in the way at ({_mm(other.x)}, '
                              f'{_mm(other.y)}) mm.')
        return replace(spot, z=stack_top(x, y, others))

    def _free_place(self, bricks, moving, near=None):
        from module11_pycram.location_designators import FreeLocation
        occupied = [(b.x, b.y) for b in bricks.values()]      # the moving brick's place too
        near = near or (moving.x, moving.y)
        location = FreeLocation(occupied, near=near, theta=moving.theta,
                                reachable=lambda pose: self._reachable(pose))
        try:
            pose = location.ground()
        except StopIteration:
            raise Refused('There is no free place on the table within reach.') from None
        p = pose.position
        return Brick(moving.name, p.x, p.y, 0.0, moving.theta)

    @staticmethod
    def _reachable(pose):
        from module11_pycram.action_designators import transport_poses
        from module11_pycram.robot_control import PoseUnreachable, compute_joint_angles
        try:
            for wrist in transport_poses(pose, pose):
                compute_joint_angles(wrist)
        except PoseUnreachable:
            return False
        return True

    # -- planning and performing -------------------------------------------------------------

    def _check(self, moves):
        """Refuse a plan the arm cannot do: every place must be in reach."""
        for move in moves:
            for brick, what in ((move.brick, f'{move.brick.name} at'), (move.to, 'the place')):
                if not self._reachable(brick.pose()):
                    raise Refused(f'{what} ({_mm(brick.x)}, {_mm(brick.y)}) mm is out '
                                  'of the arm\'s reach.')

    def _perform(self, moves, bricks):
        """Perform the transports of ``moves`` one by one, each checked (:meth:`_transport`), and
        report where the bricks ended up."""
        moves = [m for m in moves if not self._same_place(m.brick, m.to)]
        if not moves:
            self.say('  Nothing to do: the bricks are there already.')
            return
        self._check(moves)
        expected = dict(bricks)
        for m in moves:
            expected[m.to.name] = m.to
        state = dict(bricks)
        for m in moves:
            self.say(f'  plan: TransportAction {m.brick.name}: {place_of(m.brick, state)} '
                     f'-> {place_of(m.to, {**state, m.to.name: m.to})}')
            state[m.to.name] = m.to
        for move in moves:
            self._transport(move)
        now = self.scene.bricks()
        for name in dict.fromkeys(m.to.name for m in moves):
            if name not in now:
                self.say(f'  {name} has gone (fell off the table?)')
                continue
            self.say(f'  done: {describe(now[name], now)}')
            target = expected[name]
            if (_distance(now[name], target) > LANDING_TOLERANCE
                    or abs(now[name].z - target.z) > BRICK_HEIGHT / 2):
                self.say(f'  note: {name} was meant to end at ({_mm(target.x)}, '
                         f'{_mm(target.y)}, {target.z * 1000:.1f}) mm; it may have slipped.')

    def _transport(self, move):
        """Carry ``move.brick`` to ``move.to`` and check that it got there; on a failure look
        again and try again from where the brick is now (CRAM's ``with-failure-handling`` and
        ``retry``), up to :data:`ATTEMPTS` times.

        :raises TowerFell: the stack under ``move.to`` has gone (the caller plans anew)
        :raises GaveUp: every attempt failed
        """
        from module11_pycram import plans
        from module11_pycram.action_designators import (BrickMisplaced, BrickSlipped, GaveUp,
                                                         GraspFailed, TransportAction)

        brick, to, offset = move.brick, move.to, 0
        for attempt in range(1, ATTEMPTS + 1):
            grasp, put = _held_at(brick, to, GRASP_OFFSETS[offset])
            plan = TransportAction.description(grasp.pose(), put.pose())
            try:
                try:
                    self.scene.perform(plan)
                finally:
                    if self.tree:
                        plans.print_plan(plan)
                self.scene.believe(to)
                self.scene.settle()
                self._observe()
                self._check_landing(to)
                return
            except (GraspFailed, BrickSlipped, BrickMisplaced) as failure:
                reason, missed = failure, isinstance(failure, GraspFailed)
            if attempt == ATTEMPTS:
                raise GaveUp(f'gave up on {to.name} after {ATTEMPTS} attempts; the last: {reason}')
            self.say(f'  {reason}: looking again (attempt {attempt + 1} of {ATTEMPTS})')
            self.scene.settle()
            self._observe()
            now = self.scene.bricks()
            if to.name not in now:
                raise GaveUp(f'{to.name} is nowhere to be seen any more')
            found = now[to.name]
            if self._landed(found, to):
                return
            self._uncovered(found, now)
            if not self._reachable(found.pose()):
                raise Refused(f'{to.name} is now at ({_mm(found.x)}, {_mm(found.y)}) mm, out of reach.')
            # the same brick in the same place: grasp it elsewhere along its length this time
            offset = offset + 1 if missed and _distance(found, brick) < 0.003 else 0
            brick = found

    def _check_landing(self, to):
        """After a place: is the brick where it was put, and the stack it was put on still there?"""
        from module11_pycram.action_designators import BrickMisplaced, TowerFell
        now = self.scene.bricks()
        if to.z > BRICK_HEIGHT / 2 and abs(stack_top(to.x, to.y, now, without={to.name}) - to.z) > BRICK_HEIGHT / 2:
            raise TowerFell(f'the stack under {to.name} is not there any more')
        landed = now.get(to.name)
        if landed is not None and self._landed(landed, to):
            return
        where = f'it is at {place_of(landed, now)}' if landed is not None else 'it is gone'
        raise BrickMisplaced(f'{to.name} did not land where it was put; {where}')

    @staticmethod
    def _landed(brick, to):
        return _distance(brick, to) < LANDING_TOLERANCE and abs(brick.z - to.z) < BRICK_HEIGHT / 2

    @staticmethod
    def _same_place(a, b):
        return (_distance(a, b) < 0.002 and abs(a.z - b.z) < 0.002
                and abs(math.remainder(a.theta - b.theta, math.pi)) < math.radians(2))

    # -- the commands ------------------------------------------------------------------------

    def _do_help(self, command, bricks):
        self.say(HELP)

    def _do_list(self, command, bricks):
        if not bricks:
            self.say('  No bricks. "setup" puts a red, a green and a blue one on the table.')
        for brick in sorted(bricks.values(), key=lambda b: (b.z, b.name)):
            self.say(f'  {describe(brick, bricks)}')

    def _do_home(self, command, bricks):
        from module11_pycram.action_designators import GoHomeAction
        self.say('  plan: GoHomeAction')
        self.scene.perform(GoHomeAction.description())
        self.say('  done: the arm is at home')

    def _do_add(self, command, bricks):
        x, y = command.x / 1000.0, command.y / 1000.0
        name, n = command.colour, 2
        while name in bricks:
            name, n = f'{command.colour}{n}', n + 1
        spot = Brick(name, x, y, 0.0, math.radians(command.theta))
        for other in bricks.values():
            if _distance(other, spot) < CLEARANCE:
                raise Refused(f'{other.name} is in the way at ({_mm(other.x)}, {_mm(other.y)}) mm.')
        self.scene.add(name, command.colour, x, y, spot.theta)
        now = self.scene.bricks()
        self.say(f'  added {describe(now.get(name, spot), now)}')

    def _do_remove(self, command, bricks):
        brick = self._brick(command.bricks[0], bricks)
        self.scene.remove(brick.name)
        self.say(f'  removed {brick.name}')

    def _do_clear(self, command, bricks):
        for name in sorted(bricks):
            self.scene.remove(name)
        self.say(f'  removed {len(bricks)} brick(s)' if bricks else '  There are no bricks.')

    def _do_setup(self, command, bricks):
        if bricks:
            self._do_clear(command, bricks)
        for colour, x, y, theta in SETUP:
            self.scene.add(colour, colour, x / 1000.0, y / 1000.0, math.radians(theta))
        now = self.scene.bricks()
        for brick in sorted(now.values(), key=lambda b: b.x):
            self.say(f'  added {describe(brick, now)}')

    def _do_move(self, command, bricks):
        brick = self._brick(command.bricks[0], bricks)
        self._uncovered(brick, bricks)
        theta = brick.theta if command.theta is None else math.radians(command.theta)
        to = self._place_at(command.x / 1000.0, command.y / 1000.0, theta, bricks, brick)
        self._perform([Move(brick, to)], bricks)

    def _do_shift(self, command, bricks):
        brick = self._brick(command.bricks[0], bricks)
        self._uncovered(brick, bricks)
        dx, dy = DIRECTIONS[command.direction]
        d = command.distance / 1000.0
        to = self._place_at(brick.x + dx * d, brick.y + dy * d, brick.theta, bricks, brick)
        self._perform([Move(brick, to)], bricks)

    def _do_turn(self, command, bricks):
        brick = self._brick(command.bricks[0], bricks)
        self._uncovered(brick, bricks)
        to = replace(brick, theta=brick.theta + math.radians(command.theta))
        self._perform([Move(brick, to)], bricks)

    def _do_put_on(self, command, bricks):
        brick = self._brick(command.bricks[0], bricks)
        base = self._brick(command.bricks[1], bricks, free=False)
        if brick.name == base.name:
            raise Refused('A brick cannot go on itself.')
        self._uncovered(brick, bricks)
        top = stack_top(base.x, base.y, bricks, without={brick.name})
        to = Brick(brick.name, base.x, base.y, top, base.theta)
        self._perform([Move(brick, to)], bricks)

    def _do_beside(self, command, bricks):
        brick = self._brick(command.bricks[0], bricks)
        other = self._brick(command.bricks[1], bricks, free=False)
        if brick.name == other.name:
            raise Refused('A brick cannot go next to itself.')
        self._uncovered(brick, bricks)
        sides = NEXT_TO if command.direction == 'next' else (command.direction,)
        reasons = []
        for side in sides:
            dx, dy = DIRECTIONS[side]
            x, y = other.x + dx * SIDE_BY_SIDE, other.y + dy * SIDE_BY_SIDE
            try:
                to = self._place_at(x, y, other.theta, bricks, brick)
                if to.z > 0.0:
                    raise Refused(f'there is a brick {side} of {other.name}')
                if not self._reachable(to.pose()):
                    raise Refused(f'({_mm(x)}, {_mm(y)}) mm is out of reach')
            except Refused as reason:
                reasons.append(str(reason))
                continue
            self._perform([Move(brick, to)], bricks)
            return
        raise Refused(f'No room {command.direction} of {other.name}: ' + '; '.join(reasons))

    def _do_to_table(self, command, bricks):
        brick = self._brick(command.bricks[0], bricks)
        self._uncovered(brick, bricks)
        if below(brick, bricks) is None and brick.z < BRICK_HEIGHT / 2:
            raise Refused(f'{brick.name} is on the table already.')
        self._perform([Move(brick, self._free_place(bricks, brick))], bricks)

    def _do_stack(self, command, bricks):
        if command.bricks:
            chosen = []
            for word in command.bricks:
                brick = self._brick(word, {n: b for n, b in bricks.items() if n not in chosen})
                chosen.append(brick.name)
        else:       # all of them: red, green, blue first, the others by name
            chosen = sorted(bricks, key=lambda n: (COLOURS.index(colour_of(n)) if colour_of(n) else 3, n))
        if len(chosen) < 2:
            raise Refused('A stack needs at least two bricks.')
        state = dict(bricks)
        moves = []

        def move(name, to):
            moves.append(Move(state[name], to))
            state[name] = to

        base = state[chosen[0]]
        if command.x is not None:
            self._uncovered(base, state)
            move(base.name, self._place_at(command.x / 1000.0, command.y / 1000.0, base.theta,
                                           state, base, on_stack=False))
            base = state[base.name]
        elif above_of(base, state):
            raise Refused(f'{base.name} has {above_of(base, state)[0].name} on top of it, so it '
                          'cannot be the bottom of the stack.')
        for name in chosen[1:]:
            brick = state[name]
            top = stack_top(base.x, base.y, state, without={name})
            to = Brick(name, base.x, base.y, top, base.theta)
            if self._same_place(brick, to):
                continue
            self._uncovered(brick, state)
            move(name, to)
        self._perform(moves, bricks)

    def _do_swap(self, command, bricks):
        a = self._brick(command.bricks[0], bricks)
        b = self._brick(command.bricks[1], {n: x for n, x in bricks.items() if n != a.name})
        for brick in (a, b):
            self._uncovered(brick, bricks)
        if _distance(a, b) < SAME_STACK:
            raise Refused(f'{a.name} and {b.name} stand on one another: say "unstack" first.')
        parking = self._free_place(bricks, a, near=((a.x + b.x) / 2, (a.y + b.y) / 2))
        moves = [Move(a, parking),
                 Move(b, Brick(b.name, a.x, a.y, a.z, b.theta)),
                 Move(parking, Brick(a.name, b.x, b.y, b.z, a.theta))]
        self._perform(moves, bricks)

    def _do_unstack(self, command, bricks):
        state = dict(bricks)
        if command.bricks:
            start = self._brick(command.bricks[0], bricks, free=False)
            bottom = start
            while below(bottom, state) is not None:
                bottom = below(bottom, state)
            upper = above_of(bottom, state)
        else:
            upper = [b for b in state.values() if b.z > BRICK_HEIGHT / 2]
        if not upper:
            raise Refused('No brick stands on another one.')
        moves = []
        for brick in sorted(upper, key=lambda b: -b.z):        # from the top down
            to = self._free_place(state, brick)
            moves.append(Move(brick, to))
            state[brick.name] = to
        self._perform(moves, bricks)


def _along(brick, offset):
    """``brick`` with its centre moved by ``offset`` metres along its long side: a grasp point."""
    if not offset:
        return brick
    return replace(brick, x=brick.x + offset * math.cos(brick.theta),
                   y=brick.y + offset * math.sin(brick.theta))


def _held_at(brick, to, offset):
    """Where to grasp ``brick`` ``offset`` m along its long side, and where to put the gripper down
    so that the brick's centre ends at ``to``: the same offset, the other way round when the
    gripper holds the brick turned by 180 degrees at one end (see ``gripper_turn``)."""
    if not offset:
        return brick, to
    from module11_pycram.action_designators import gripper_turn
    flipped = abs(gripper_turn(brick.pose()) - gripper_turn(to.pose())) > math.pi / 2
    return _along(brick, offset), _along(to, -offset if flipped else offset)


def run(world, real=False, sentences=(), tree=False, say=print, ask=input, see=False):
    """The ``command`` program: perform ``sentences``, or ask for commands until *quit*.

    :param see: the bricks are seen by the overhead camera (with ``real``)
    :return: the number of commands that failed
    """
    scene = (SeeingScene(world) if see else GazeboScene(world)) if real else WorldScene(world)
    if real:
        say('Looking for the simulator ...')
        try:
            scene.wait_for_simulator()
        except SceneError as error:
            say(str(error))
            return 1
    commander = Commander(scene, say=say, tree=tree)
    failures = 0
    if sentences:
        for sentence in sentences:
            say(f'> {sentence}')
            status = commander.handle(sentence)
            if status == 'quit':
                break
            failures += status == 'failed'
        return failures
    say('Tell the arm what to do with the bricks; "help" lists the commands, "quit" ends.')
    commander.handle('list')
    while True:
        try:
            sentence = ask('al5d> ')
        except (EOFError, KeyboardInterrupt):
            say('')
            break
        status = commander.handle(sentence)
        if status == 'quit':
            break
        failures += status == 'failed'
    return failures
