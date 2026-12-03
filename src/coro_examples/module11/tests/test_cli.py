"""The command-line options of pick_and_place (no CoraPlex needed)."""

from module11.pick_and_place import build_parser


def test_defaults():
    args = build_parser().parse_args([])
    assert not args.rviz and not args.simulator and args.delay is None
    assert args.source == (-60.0, 175.0, 0.0)


def test_rviz_and_delay():
    args = build_parser().parse_args(['--rviz', '--delay', '0.2'])
    assert args.rviz and args.delay == 0.2
