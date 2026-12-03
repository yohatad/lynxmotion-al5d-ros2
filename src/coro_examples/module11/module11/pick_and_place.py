"""Pick a brick and place it: ``python -m module11.pick_and_place``.

Runs :class:`~module11.actions.PickAndPlaceAction` on the AL5D in a CoraPlex world. With
``--simulator`` the same steps are also sent to the Gazebo simulator (start it first with
``ros2 launch lynxmotion_al5d_description sim.launch.py``).
"""

import argparse


def build_parser():
    """Return the command-line parser."""
    parser = argparse.ArgumentParser(description='Pick and place a brick with CoraPlex.')
    parser.add_argument('--source', type=float, nargs=3, default=(-60.0, 175.0, 0.0),
                        metavar=('X', 'Y', 'Z'),
                        help='brick position in mm (default: %(default)s)')
    parser.add_argument('--destination', type=float, nargs=3, default=(60.0, 175.0, 0.0),
                        metavar=('X', 'Y', 'Z'),
                        help='place position in mm (default: %(default)s)')
    parser.add_argument('--source-phi', type=float, default=90.0,
                        help='brick orientation about the vertical axis in degrees')
    parser.add_argument('--destination-phi', type=float, default=0.0,
                        help='brick orientation at the destination in degrees')
    parser.add_argument('--simulator', action='store_true',
                        help='also move the arm in the Gazebo simulator')
    parser.add_argument('--rviz', action='store_true',
                        help='publish the CoraPlex world for RViz2 (/tf and the MarkerArray '
                             '/semworld/viz_marker)')
    parser.add_argument('--delay', type=float, default=None,
                        help='seconds to wait after each step (default 0.5 with --rviz, else 0)')
    return parser


def main(argv=None):
    """Run the pick and place; the joint values at the end are printed."""
    args = build_parser().parse_args(argv)

    from module11.actions import PickAndPlaceAction
    from module11.al5d import joint_positions, make_arm

    world, robot = make_arm()
    action = PickAndPlaceAction(*args.source, *args.destination,
                                args.source_phi, args.destination_phi)
    print(f'{len(action.steps())} steps')

    delay = args.delay if args.delay is not None else (0.5 if args.rviz else 0.0)
    stop_rviz = None
    if args.rviz:
        from module11.al5d import show_in_rviz
        stop_rviz = show_in_rviz(world)
        print('RViz2: fixed frame lynxmotion_al5d/world, MarkerArray /semworld/viz_marker '
              '(durability Transient Local)')
    try:
        _execute(args, action, world, robot, delay)
    finally:
        if stop_rviz is not None:
            stop_rviz()

    for name, value in joint_positions(world).items():
        print(f'{name:8s} {value:8.4f}')


def _execute(args, action, world, robot, delay):
    """Run ``action``; step by step when the steps should be seen (simulator, RViz, delay)."""
    import time
    from module11.al5d import run

    if args.simulator:
        from module11.ros2_bridge import ArmMirror, run_mirrored
        mirror = ArmMirror()
        try:
            mirror.wait_for_simulator()
            arrived = run_mirrored(action, world, robot, mirror)
            print(f'the simulator reached {arrived} of {len(action.steps())} steps')
        finally:
            mirror.close()
    elif delay > 0:
        for step in action.steps():
            run(step, world, robot)
            time.sleep(delay)
    else:
        run(action, world, robot)


if __name__ == '__main__':
    main()
