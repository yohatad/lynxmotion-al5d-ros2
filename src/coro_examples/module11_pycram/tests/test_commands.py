"""The ``command`` program in the world model: sentences in, bricks moved (simulated_robot)."""

import math

import pytest

from module11_pycram.commands import BRICK_HEIGHT, Commander, WorldScene


@pytest.fixture
def commander(world):
    """A commander on the world model with the red, green and blue bricks of ``setup``."""
    world_, _ = world
    for obj in list(world_.objects):
        if obj.name.startswith('brick_'):
            obj.remove()
    said = []
    commander = Commander(WorldScene(world_), say=said.append)
    commander.said = said
    assert commander.handle('setup') == 'ok'
    return commander


def bricks(commander):
    return commander.scene.bricks()


def at(brick, x, y, z=0.0):
    return (math.hypot(brick.x - x, brick.y - y) < 0.001 and abs(brick.z - z) < 0.001)


def test_setup_puts_three_bricks_on_the_table(commander):
    b = bricks(commander)
    assert sorted(b) == ['blue', 'green', 'red']
    assert at(b['red'], -0.060, 0.160) and at(b['green'], 0.0, 0.160) and at(b['blue'], 0.060, 0.160)


def test_put_on_and_stack_build_a_tower(commander):
    assert commander.handle('put red on blue') == 'ok'
    assert commander.handle('put green on top of red') == 'ok'
    b = bricks(commander)
    assert at(b['blue'], 0.060, 0.160)
    assert at(b['red'], 0.060, 0.160, BRICK_HEIGHT)
    assert at(b['green'], 0.060, 0.160, 2 * BRICK_HEIGHT)


def test_stack_at_a_place(commander):
    assert commander.handle('stack green blue red at 0 200') == 'ok'
    b = bricks(commander)
    assert at(b['green'], 0.0, 0.200)
    assert at(b['blue'], 0.0, 0.200, BRICK_HEIGHT)
    assert at(b['red'], 0.0, 0.200, 2 * BRICK_HEIGHT)


def test_unstack_puts_every_brick_on_the_table(commander):
    commander.handle('stack all')
    assert commander.handle('unstack') == 'ok'
    b = bricks(commander)
    assert all(brick.z < 0.001 for brick in b.values())
    assert all(math.hypot(p.x - q.x, p.y - q.y) > 0.035
               for p in b.values() for q in b.values() if p.name < q.name)


def test_swap_exchanges_the_places(commander):
    assert commander.handle('swap red and blue') == 'ok'
    b = bricks(commander)
    assert at(b['red'], 0.060, 0.160) and at(b['blue'], -0.060, 0.160) and at(b['green'], 0.0, 0.160)


def test_relative_places_and_moves(commander):
    assert commander.handle('move green to 0 210') == 'ok'
    assert commander.handle('put red left of green') == 'ok'
    assert at(bricks(commander)['red'], -0.045, 0.210)
    assert commander.handle('move blue 2 cm closer') == 'ok'
    assert at(bricks(commander)['blue'], 0.060, 0.140)
    assert commander.handle('turn blue 45') == 'ok'
    assert math.degrees(math.remainder(bricks(commander)['blue'].theta, math.pi)) == pytest.approx(-45, abs=0.5)


@pytest.mark.parametrize('sentence, reason', [
    ('move red to 0 400', "out of the arm's reach"),
    ('move red to 20 160', 'green is in the way'),
    ('put red on red', 'cannot go on itself'),
    ('move yellow to 0 200', 'Which brick?'),
    ('put purple on red', 'Where to?'),
    ('remove brick7', 'no brick called brick7'),
])
def test_refusals_move_nothing(commander, sentence, reason):
    before = bricks(commander)
    assert commander.handle(sentence) == 'failed'
    assert reason in commander.said[-1]
    assert bricks(commander) == before


def test_a_covered_brick_is_not_moved(commander):
    commander.handle('put red on blue')
    assert commander.handle('move blue to 0 220') == 'failed'
    assert 'has red on top of it' in commander.said[-1]
