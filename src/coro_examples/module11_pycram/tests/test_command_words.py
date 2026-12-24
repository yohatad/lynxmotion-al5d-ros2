"""The sentences of the ``command`` program: what each one is understood as (no PyCRAM needed)."""

import pytest

from module11_pycram.commands import NotUnderstood, parse


@pytest.mark.parametrize('sentence, kind, bricks, values', [
    ('move the red brick to 60, 175', 'move', ['red'], {'x': 60, 'y': 175, 'theta': None}),
    ('move red to 6 cm 17.5 cm', 'move', ['red'], {'x': 60, 'y': 175}),
    ('move red to 60 175 turned 45', 'move', ['red'], {'theta': 45}),
    ('move brick1 to 0 200', 'move', ['brick1'], {'x': 0, 'y': 200}),
    ('Please put the blue brick onto the red one.', 'put_on', ['blue', 'red'], {}),
    ('put green on top of red', 'put_on', ['green', 'red'], {}),
    ('stack red on blue', 'put_on', ['red', 'blue'], {}),
    ('red on blue', 'put_on', ['red', 'blue'], {}),
    ('pick up the red brick and put it on the blue one', 'put_on', ['red', 'blue'], {}),
    ('move red to the left of blue', 'beside', ['red', 'blue'], {'direction': 'left'}),
    ('put red in front of blue', 'beside', ['red', 'blue'], {'direction': 'front'}),
    ('put red behind blue', 'beside', ['red', 'blue'], {'direction': 'behind'}),
    ('put red next to blue', 'beside', ['red', 'blue'], {'direction': 'next'}),
    ('move red 3 cm to the right', 'shift', ['red'], {'direction': 'right', 'distance': 30}),
    ('move red left', 'shift', ['red'], {'direction': 'left', 'distance': 40}),
    ('rotate red by 45 degrees', 'turn', ['red'], {'theta': 45}),
    ('turn red 30°', 'turn', ['red'], {'theta': 30}),
    ('turn red', 'turn', ['red'], {'theta': 90}),
    ('put red on the table', 'to_table', ['red'], {}),
    ('build a tower with red, green and blue', 'stack', ['red', 'green', 'blue'], {'x': None}),
    ('stack red green blue at 0 200', 'stack', ['red', 'green', 'blue'], {'x': 0, 'y': 200}),
    ('stack all bricks', 'stack', [], {}),
    ('swap red and green', 'swap', ['red', 'green'], {}),
    ('unstack', 'unstack', [], {}),
    ('unstack red', 'unstack', ['red'], {}),
    ('add a blue brick at 0 220', 'add', [], {'colour': 'blue', 'x': 0, 'y': 220, 'theta': 90}),
    ('add red at -60 160 turned 0', 'add', [], {'colour': 'red', 'x': -60, 'y': 160, 'theta': 0}),
    ('remove the green brick', 'remove', ['green'], {}),
    ('remove all bricks', 'clear', [], {}),
    ('clear the table', 'clear', [], {}),
    ('set up', 'setup', [], {}),
    ('go home', 'home', [], {}),
    ('where is the red brick', 'list', [], {}),
    ('help', 'help', [], {}),
    ('quit', 'quit', [], {}),
])
def test_sentences(sentence, kind, bricks, values):
    command = parse(sentence, names={'brick1'})
    assert command.kind == kind
    assert command.bricks == bricks
    for name, value in values.items():
        assert getattr(command, name) == value, name


@pytest.mark.parametrize('sentence, hint', [
    ('dance', 'help'),
    ('move red', 'Where to?'),
    ('move it to 60 175', 'Which brick?'),
    ('add red', 'colour and where'),
    ('swap red', 'two bricks'),
    ('put red next to', 'Next to which brick?'),
    ('', 'help'),
])
def test_what_is_not_understood_gets_a_hint(sentence, hint):
    with pytest.raises(NotUnderstood, match=hint):
        parse(sentence)
