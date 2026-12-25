"""Seeing the bricks: the camera model, colour detection and the belief state (no PyCRAM needed).

``data/overhead_camera.png`` is an image of the simulated overhead camera with a red brick at
(60, 200) mm turned 0 degrees, a green one at (-50, 130) mm turned 90 and a blue one at (0, 250) mm
turned 45, all on the wooden table.
"""

import math
from pathlib import Path

import pytest

from module11_pycram.commands import Brick, colour_of
from module11_pycram.perception import (BLOB_HEIGHT, BRICK_HEIGHT, BRICK_LENGTH, BRICK_WIDTH,
                                        CameraModel, Seen, update)

IMAGE = Path(__file__).parent / 'data' / 'overhead_camera.png'
TRUTH = {'red': (0.060, 0.200, 0.0), 'green': (-0.050, 0.130, 90.0), 'blue': (0.0, 0.250, 45.0)}
WOOD = (0.58, 0.39, 0.22)
CAMERA = CameraModel()


def turned(a, b):
    """Degrees between two directions of a long side (a brick turned by 180 is the same)."""
    return abs(math.degrees(math.remainder(a - b, math.pi)))


# ---------------------------------------------------------------------------------- camera

def test_the_centre_of_the_image_is_under_the_camera():
    assert CAMERA.to_table(320, 240, 0.0) == pytest.approx((0.0, 0.17))


@pytest.mark.parametrize('x, y, height', [(0.06, 0.2, 0.0), (-0.1, 0.05, 0.0), (0.03, 0.28, 0.0192)])
def test_pixel_and_table_point_are_one_another(x, y, height):
    u, v = CAMERA.to_pixel(x, y, height)
    assert CAMERA.to_table(u, v, height) == pytest.approx((x, y))


def test_right_in_the_image_is_x_and_up_is_y():
    u0, v0 = CAMERA.to_pixel(0.0, 0.17, 0.0)
    u1, v1 = CAMERA.to_pixel(0.01, 0.18, 0.0)
    assert u1 > u0 and v1 < v0


def test_the_camera_sees_the_middle_of_the_table_but_not_its_corner():
    assert CAMERA.sees(0.0, 0.2)
    assert not CAMERA.sees(0.25, 0.0)


# ---------------------------------------------------------------------------------- detect

def _rgb(path):
    cv2 = pytest.importorskip('cv2')
    return cv2.cvtColor(cv2.imread(str(path)), cv2.COLOR_BGR2RGB)


def _table(shade=1.0):
    np = pytest.importorskip('numpy')
    return np.full((480, 640, 3), [round(255 * c * shade) for c in WOOD], np.uint8)


def _draw(image, colour, x, y, theta, width=BRICK_WIDTH):
    """A brick seen from above, drawn as a filled rectangle at the height of its blob."""
    cv2 = pytest.importorskip('cv2')
    np = pytest.importorskip('numpy')
    u, v = CAMERA.to_pixel(x, y, BLOB_HEIGHT)
    scale = CAMERA.f / (CAMERA.z0 - BLOB_HEIGHT)
    box = cv2.boxPoints(((u, v), (BRICK_LENGTH * scale, width * scale), -math.degrees(theta)))
    rgb = {'red': (200, 20, 20), 'green': (20, 180, 20), 'blue': (20, 20, 200)}[colour]
    cv2.fillPoly(image, [np.intp(np.round(box))], rgb)


def test_three_bricks_on_the_wooden_table_are_found():
    from module11_pycram.perception import detect
    seen = detect(_rgb(IMAGE))
    assert sorted(s.colour for s in seen) == ['blue', 'green', 'red']
    for s in seen:
        x, y, theta = TRUTH[s.colour]
        assert math.hypot(s.x - x, s.y - y) < 0.002, f'{s.colour} at ({s.x:.4f}, {s.y:.4f})'
        assert turned(s.theta, math.radians(theta)) < 2.0, f'{s.colour} turned {math.degrees(s.theta):.1f}'
        assert s.flat


@pytest.mark.parametrize('shade', [1.0, 0.45], ids=['lit', 'in-shadow'])
def test_the_wooden_table_is_not_a_brick(shade):
    from module11_pycram.perception import detect
    assert detect(_table(shade)) == []


@pytest.mark.parametrize('theta', [0.0, 30.0, -60.0, 90.0])
def test_a_drawn_brick_is_found_where_it_was_drawn(theta):
    from module11_pycram.perception import detect
    image = _table()
    _draw(image, 'green', 0.04, 0.21, math.radians(theta))
    [seen] = detect(image)
    assert seen.colour == 'green' and seen.flat
    assert math.hypot(seen.x - 0.04, seen.y - 0.21) < 0.001
    assert turned(seen.theta, math.radians(theta)) < 2.0


def test_a_brick_on_its_side_does_not_lie_flat():
    from module11_pycram.perception import detect
    image = _table()
    _draw(image, 'red', -0.03, 0.18, 0.0, width=BRICK_HEIGHT)
    [seen] = detect(image)
    assert not seen.flat


# ---------------------------------------------------------------------------------- belief

def seen(colour, x, y, z=0.0, theta=0.0, flat=True):
    """What :func:`detect` reports for a brick of ``colour`` with its bottom at (x, y, z)."""
    u, v = CAMERA.to_pixel(x, y, z + BLOB_HEIGHT)
    tx, ty = CAMERA.to_table(u, v, BLOB_HEIGHT)          # detect assumes the table
    return Seen(colour, tx, ty, theta, 64.0, flat, u, v)


def look(belief, *seen_bricks):
    return update({b.name: b for b in belief}, list(seen_bricks), CAMERA, Brick, colour_of)


def near(brick, x, y, z=0.0):
    return math.hypot(brick.x - x, brick.y - y) < 0.001 and abs(brick.z - z) < 0.001


def test_a_brick_where_it_was_believed_gets_the_measured_pose():
    belief, notes = look([Brick('red', 0.060, 0.200, 0.0, 0.0)], seen('red', 0.062, 0.199, theta=0.1))
    assert near(belief['red'], 0.062, 0.199) and belief['red'].theta == pytest.approx(0.1)
    assert notes == []


def test_a_brick_seen_elsewhere_has_moved():
    belief, notes = look([Brick('red', 0.060, 0.200, 0.0, 0.0)], seen('red', -0.050, 0.130))
    assert near(belief['red'], -0.050, 0.130)
    assert notes == ['red has moved to (-50, 130) mm']


def test_a_brick_nobody_knew_of_is_new():
    belief, notes = look([Brick('green', 0.0, 0.2, 0.0, 0.0)], seen('green', 0.0, 0.2), seen('green', 0.06, 0.25))
    assert sorted(belief) == ['green', 'green2'] and near(belief['green2'], 0.06, 0.25)
    assert notes == ['there is a new brick, green2, at (60, 250) mm']


def test_a_visible_brick_that_is_not_seen_is_gone():
    belief, notes = look([Brick('blue', 0.0, 0.2, 0.0, 0.0)])
    assert belief == {} and notes == ['blue is not there any more']


def test_a_brick_out_of_sight_stays():
    belief, notes = look([Brick('blue', 0.25, 0.02, 0.0, 0.0)])
    assert 'blue' in belief and notes == []


def test_a_brick_under_another_stays_and_the_top_one_keeps_its_height():
    tower = [Brick('blue', 0.0, 0.2, 0.0, 0.0), Brick('red', 0.0, 0.2, BRICK_HEIGHT, 0.0)]
    belief, notes = look(tower, seen('red', 0.0, 0.2, BRICK_HEIGHT))
    assert near(belief['blue'], 0.0, 0.2) and near(belief['red'], 0.0, 0.2, BRICK_HEIGHT)
    assert notes == []


def test_a_brick_taken_off_a_stack_uncovers_the_one_below():
    tower = [Brick('blue', 0.0, 0.2, 0.0, 0.0), Brick('red', 0.0, 0.2, BRICK_HEIGHT, 0.0)]
    belief, notes = look(tower, seen('blue', 0.0, 0.2), seen('red', 0.06, 0.25))
    assert near(belief['blue'], 0.0, 0.2) and near(belief['red'], 0.06, 0.25)
    assert notes == ['red has moved to (60, 250) mm']


def test_a_brick_whose_support_has_gone_falls():
    tower = [Brick('blue', 0.0, 0.2, 0.0, 0.0), Brick('red', 0.0, 0.2, BRICK_HEIGHT, 0.0),
             Brick('green', 0.0, 0.2, 2 * BRICK_HEIGHT, 0.0)]
    belief, notes = look(tower, seen('green', 0.0, 0.2, 2 * BRICK_HEIGHT), seen('red', -0.05, 0.22))
    assert near(belief['red'], -0.05, 0.22)
    assert belief['green'].z == pytest.approx(BRICK_HEIGHT)
    assert 'green has fallen to 9.6 mm' in notes


def test_a_brick_that_does_not_lie_flat_is_noted():
    belief, notes = look([], seen('red', 0.0, 0.2, flat=False))
    assert not belief['red'].flat
    assert 'red does not lie flat' in notes
