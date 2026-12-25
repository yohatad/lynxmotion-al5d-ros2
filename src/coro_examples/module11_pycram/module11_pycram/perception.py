"""Seeing the bricks: the overhead camera, colour segmentation and the belief state.

The simulated arm has a camera 25 cm above the table, looking straight down
(``camera_link`` in ``urdf/lynxmotion_al5d_pltw.xacro``). A brick is found in its image by its
colour, as in module 5 (``colourSegmentation``, ``contourExtraction``): the pixels in the hue range
of red, green or blue with a strong saturation form a blob, ``minAreaRect`` gives the blob's centre
and the direction of its long side, and the pinhole model of the camera turns the centre into a
position on the table.

The camera sees only the top brick of a stack. What lies underneath comes from the *belief
state*: the bricks the program believes are on the table, which the arm's own actions update (a
brick it put on another stays there in the belief) and every look corrects (a brick seen
elsewhere has moved, a brick no longer seen where it should be visible is gone).

=========================================  =================================================
Module 5 (C++)                             Here
=========================================  =================================================
``colourSegmentation``: hue/saturation     :data:`COLOUR_RANGES`, ``cv2.inRange``
``contourExtraction``                      ``cv2.findContours`` + ``cv2.minAreaRect``
``cameraModel`` / inverse perspective      :class:`CameraModel` (pinhole, plane at a height)
=========================================  =================================================
"""

import math
from dataclasses import dataclass

#: Where the overhead camera is (m): above the table, looking straight down
CAMERA_POSITION = (0.0, 0.17, 0.25)
#: Its image (pixels) and horizontal field of view (rad), as in the xacro
IMAGE_SIZE = (640, 480)
HORIZONTAL_FOV = 1.2
CAMERA_TOPIC = '/lynxmotion_al5d/external_vision/image_raw'

BRICK_LENGTH, BRICK_WIDTH, BRICK_HEIGHT = 0.032, 0.0158, 0.0096
#: Height (m) above the brick's bottom at which the centre of its blob is taken: below its top
#: (9.6 mm), because the blob also holds the side faces that face the camera. Fitted in Gazebo to
#: 35 bricks at random places, angles and heights: then 0.4 mm off on average, 0.7 mm at most.
BLOB_HEIGHT = 0.0058

#: HSV ranges (OpenCV: hue 0..179, saturation and value 0..255) of the colours of the bricks. The
#: wooden table (hue about 15, saturation about 90, darker in shadow), the black and grey parts of
#: the arm and the light floor all stay outside them.
COLOUR_RANGES = {
    'red': (((0, 120, 40), (8, 255, 255)), ((170, 120, 40), (179, 255, 255))),
    'green': (((40, 120, 40), (85, 255, 255)),),
    'blue': (((100, 120, 40), (135, 255, 255)),),
}
#: Blobs smaller than this (pixels) are noise; a flat brick on the table covers about 1900
MIN_AREA = 400
#: A brick lies flat when its blob is at least this wide for its length (15.8 / 32 = 0.49 flat,
#: 9.6 / 32 = 0.30 on its side)
FLAT_RATIO = 0.40


@dataclass(frozen=True)
class Seen:
    """A brick in the image: colour, centre (m) and orientation (rad, long side to x, in
    (-pi/2, pi/2]) on the table, its long side in pixels, and whether it lies flat."""

    colour: str
    x: float
    y: float
    theta: float
    length_px: float
    flat: bool
    u: float = 0.0
    v: float = 0.0


class CameraModel:
    """Pinhole model of the overhead camera: pixel and height to a point on the table.

    The image's right is +x and its top is +y (away from the arm), as Gazebo renders it.
    """

    def __init__(self, position=CAMERA_POSITION, size=IMAGE_SIZE, fov=HORIZONTAL_FOV):
        self.x0, self.y0, self.z0 = position
        self.width, self.height = size
        self.f = size[0] / 2.0 / math.tan(fov / 2.0)
        self.cx, self.cy = size[0] / 2.0, size[1] / 2.0

    def to_table(self, u, v, height):
        """The point (x, y) in metres at ``height`` above the table that pixel (u, v) shows."""
        depth = self.z0 - height
        return (self.x0 + (u - self.cx) * depth / self.f,
                self.y0 - (v - self.cy) * depth / self.f)

    def to_pixel(self, x, y, height):
        depth = self.z0 - height
        return (self.cx + (x - self.x0) * self.f / depth,
                self.cy - (y - self.y0) * self.f / depth)

    def sees(self, x, y, height=0.0, margin=10):
        """Whether the point lies in the image, ``margin`` pixels inside its border."""
        u, v = self.to_pixel(x, y, height)
        return margin <= u <= self.width - margin and margin <= v <= self.height - margin


def detect(image, camera=None, height=0.0):
    """The bricks in an RGB image (numpy array, rows x columns x 3).

    :param height: height (m) of the bottom of the bricks, for the pixel-to-table conversion;
        bricks on the table by default (:func:`refine` corrects it for stacked ones)
    """
    import cv2
    import numpy as np

    camera = camera or CameraModel()
    hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
    kernel = np.ones((3, 3), np.uint8)
    found = []
    for colour, ranges in COLOUR_RANGES.items():
        mask = None
        for low, high in ranges:
            part = cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if cv2.contourArea(contour) < MIN_AREA:
                continue
            (u, v), _, _ = rect = cv2.minAreaRect(contour)
            corners = cv2.boxPoints(rect)
            edges = [corners[(i + 1) % 4] - corners[i] for i in range(2)]
            long_edge, short_edge = sorted(edges, key=lambda e: -float(np.hypot(*e)))
            length, width = float(np.hypot(*long_edge)), float(np.hypot(*short_edge))
            # the image's v axis points down, the table's y axis up
            theta = _half_turn(math.atan2(-float(long_edge[1]), float(long_edge[0])))
            x, y = camera.to_table(u, v, height + BLOB_HEIGHT)
            found.append(Seen(colour, x, y, theta, length, width >= FLAT_RATIO * length, u, v))
    return found


def refine(seen, height, camera=None):
    """``seen`` with its position worked out again for a brick whose bottom is at ``height``."""
    camera = camera or CameraModel()
    x, y = camera.to_table(seen.u, seen.v, height + BLOB_HEIGHT)
    return Seen(seen.colour, x, y, seen.theta, seen.length_px, seen.flat, seen.u, seen.v)


def _half_turn(theta):
    t = math.remainder(theta, math.pi)
    return math.pi / 2 if t <= -math.pi / 2 + 1e-9 else t


# ---------------------------------------------------------------------------------- belief

#: A brick seen this close (m) to where it is believed to be is that brick
SAME_PLACE = 0.025
#: Bricks whose centres are this close (m) stand on one another
SAME_STACK = 0.012


def update(belief, seen, camera=None, brick_type=None, colour_of=None):
    """The belief state after a look: ``belief`` (name -> Brick) corrected by ``seen``.

    1. A seen brick near a believed brick of its colour that should be visible (the top of its
       stack) is that brick: its position and orientation are taken from the image.
    2. A seen brick far from every believed brick of its colour is one of them that has moved
       (the nearest unseen one), or else a new one.
    3. A believed brick that should be visible but was not seen is gone; one the camera cannot
       see (under another brick, outside the image) stays.

    The height of a brick comes from the belief: on the table, or on the stack it is seen on.

    :param brick_type: the class of the bricks (``commands.Brick``: name, x, y, z, theta, flat)
    :param colour_of: the colour of a brick's name (``commands.colour_of``)
    :return: ``(new belief, list of what changed, in words)``
    """
    camera = camera or CameraModel()
    belief = dict(belief)
    notes = []

    def on_top(brick):
        return not any(other.name != brick.name and _near(other, brick, SAME_STACK)
                       and other.z > brick.z + BRICK_HEIGHT / 2 for other in belief.values())

    def visible(brick):
        return on_top(brick) and camera.sees(brick.x, brick.y, brick.z)

    def top_at(x, y, without):
        tops = [b.z + BRICK_HEIGHT for b in belief.values()
                if b.name != without and math.hypot(b.x - x, b.y - y) < SAME_STACK]
        return max(tops, default=0.0)

    unmatched = []
    matched = set()
    # 1. still where it was: the highest believed brick of its colour right there
    for s in seen:
        candidates = []
        for brick in belief.values():
            if brick.name in matched or colour_of(brick.name) != s.colour:
                continue
            exact = refine(s, brick.z, camera)
            if math.hypot(exact.x - brick.x, exact.y - brick.y) < SAME_PLACE:
                candidates.append((brick, exact))
        if not candidates:
            unmatched.append(s)
            continue
        brick, exact = max(candidates, key=lambda c: c[0].z)
        belief[brick.name] = brick_type(brick.name, exact.x, exact.y, brick.z, exact.theta, s.flat)
        matched.add(brick.name)
        if not s.flat:
            notes.append(f'{brick.name} does not lie flat')
    # 2. moved (the nearest believed brick of its colour not seen yet), or new
    for s in unmatched:
        missing = [b for b in belief.values() if b.name not in matched and colour_of(b.name) == s.colour]
        if missing:
            name = min(missing, key=lambda b: math.hypot(b.x - s.x, b.y - s.y)).name
            z = top_at(s.x, s.y, without=name)
            exact = refine(s, z, camera)
            notes.append(f'{name} has moved to ({exact.x * 1000:.0f}, {exact.y * 1000:.0f}) mm')
        else:
            name, n = s.colour, 2
            while name in belief:
                name, n = f'{s.colour}{n}', n + 1
            z = top_at(s.x, s.y, without=None)
            exact = refine(s, z, camera)
            notes.append(f'there is a new brick, {name}, at ({exact.x * 1000:.0f}, {exact.y * 1000:.0f}) mm')
        belief[name] = brick_type(name, exact.x, exact.y, z, exact.theta, s.flat)
        matched.add(name)
        if not s.flat:
            notes.append(f'{name} does not lie flat')
    # 3. gone: not seen although nothing hides it (removing one can uncover the next)
    while True:
        gone = [n for n in belief if n not in matched and visible(belief[n])]
        if not gone:
            break
        for name in gone:
            del belief[name]
            notes.append(f'{name} is not there any more')
    # 4. nothing floats: a brick whose support has gone lies on what is left under it
    for brick in sorted(belief.values(), key=lambda b: b.z):
        under = [b.z + BRICK_HEIGHT for b in belief.values()
                 if b.name != brick.name and b.z < brick.z - BRICK_HEIGHT / 2
                 and math.hypot(b.x - brick.x, b.y - brick.y) < SAME_STACK]
        z = max(under, default=0.0)
        if z < brick.z - BRICK_HEIGHT / 2:
            belief[brick.name] = brick_type(brick.name, brick.x, brick.y, z, brick.theta, brick.flat)
            notes.append(f'{brick.name} has fallen to {z * 1000:.1f} mm')
    return belief, notes


def not_flat(seen):
    """The colours of the bricks in ``seen`` that do not lie flat."""
    return {s.colour for s in seen if not s.flat}


def _near(a, b, distance):
    return math.hypot(a.x - b.x, a.y - b.y) < distance
