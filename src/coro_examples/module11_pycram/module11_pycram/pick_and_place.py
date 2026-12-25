"""Command-line program: run the AL5D plans in the world model, in Gazebo or on the real arm.

    module11-pycram pick-and-place --source -60 175 --destination 60 175 --source-theta 90
    module11-pycram demo --gui                 # PyBullet window with the world model
    module11-pycram demo --rviz --delay 0.2    # the world model in RViz2 (/pycram/viz_marker)
    module11-pycram demo --real --pause 1      # Gazebo (or the real arm) does the motions
    module11-pycram shuttle --times 2
    module11-pycram first-reachable            # failure handling: next solution
    module11-pycram command --real             # commands in words for Gazebo (see commands.py)
    module11-pycram command --real --say "setup" --say "put red on blue"
    module11-pycram command --real --see       # the bricks seen by the overhead camera

Positions are in millimetres and angles in degrees, as in module 4.
"""

import argparse
import math


def _pose(xy, theta):
    from module11_pycram.action_designators import brick_pose
    return brick_pose(xy[0] / 1000.0, xy[1] / 1000.0, theta=math.radians(theta))


def build_plan(args):
    """The plan for the chosen command, the bricks for the world model ((x, y) mm, theta deg),
    and whether a failure should be answered with the designator's next solution."""
    from module11_pycram import plans
    from module11_pycram.action_designators import DemoAction, PickAction, PickAndPlaceAction

    if args.command == 'pick-and-place':
        source, destination = (_pose(args.source, args.source_theta),
                               _pose(args.destination, args.destination_theta))
        plan = PickAndPlaceAction.description(source, destination)
        return plan, [(args.source, args.source_theta)], False
    if args.command == 'demo':
        return DemoAction.description(args.pause), [((0, 187), 90)], False
    if args.command == 'shuttle':
        a, b = _pose((-60, 175), 90), _pose((60, 175), 90)
        return plans.shuttle_plan(a, b, args.times), [((-60, 175), 90)], False
    if args.command == 'first-reachable':
        # the first brick is out of reach (400 mm away); the plan falls back to the second
        bricks = [((0, 400), 0), ((60, 175), 90)]
        plan = PickAction.description([_pose(xy, theta) for xy, theta in bricks])
        return plan, bricks, True
    raise ValueError(args.command)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=['pick-and-place', 'demo', 'shuttle', 'first-reachable', 'command'])
    parser.add_argument('--source', nargs=2, type=float, default=(-60, 175), metavar=('X', 'Y'))
    parser.add_argument('--destination', nargs=2, type=float, default=(60, 175), metavar=('X', 'Y'))
    parser.add_argument('--source-theta', type=float, default=90.0)
    parser.add_argument('--destination-theta', type=float, default=0.0)
    parser.add_argument('--pause', type=float, default=0.0, help='seconds after each demo step')
    parser.add_argument('--times', type=int, default=2, help='round trips of the shuttle')
    parser.add_argument('--gui', action='store_true', help="open PyBullet's window")
    parser.add_argument('--rviz', action='store_true',
                        help='publish the world model for RViz2 (MarkerArray /pycram/viz_marker, frame map)')
    parser.add_argument('--delay', type=float, default=None,
                        help='seconds after each motion in the world model (default 0.2 with --gui or --rviz, else 0)')
    parser.add_argument('--real', action='store_true',
                        help='execute on Gazebo or the real arm (real_robot) instead of the world model')
    parser.add_argument('--say', action='append', default=[], metavar='SENTENCE',
                        help='command: carry out SENTENCE (repeat for several) instead of asking')
    parser.add_argument('--tree', action='store_true', help='command: print the plan tree of every plan')
    parser.add_argument('--see', action='store_true',
                        help='command --real: find the bricks with the overhead camera instead of Gazebo')
    args = parser.parse_args(argv)

    from pycram.process_module import real_robot, simulated_robot
    from module11_pycram import plans
    from module11_pycram.robot import make_world, spawn_brick

    from datetime import timedelta
    from pycram.process_module import ProcessModule

    world, robot = make_world(gui=args.gui)
    markers = None
    if args.rviz:
        from pycram.ros_utils.viz_marker_publisher import VizMarkerPublisher
        markers = VizMarkerPublisher()
    # without a pause the world model finishes before anyone sees it (real_robot ignores this)
    delay = args.delay if args.delay is not None else (0.2 if args.gui or args.rviz else 0.0)
    ProcessModule.execution_delay = timedelta(seconds=delay)
    try:
        if args.command == 'command':
            from module11_pycram.commands import run
            if args.see and not args.real:
                parser.error('--see needs --real: the camera is in Gazebo')
            failures = run(world, real=args.real, sentences=args.say, tree=args.tree, see=args.see)
            return 1 if failures else 0
        plan, bricks, next_solution = build_plan(args)
        for i, ((x, y), theta) in enumerate(bricks):
            spawn_brick(x / 1000.0, y / 1000.0, theta=math.radians(theta), name=f'brick{i}')
        with (real_robot if args.real else simulated_robot):
            if next_solution:
                plans.perform_next_solution(plan)
            else:
                plan.perform()
        plans.print_plan(plan)
        for obj in world.objects:
            if obj.name.startswith('brick'):
                p = obj.get_position()
                print(f'{obj.name}: ({p.x * 1000:.0f}, {p.y * 1000:.0f}, {p.z * 1000:.0f}) mm')
        if args.gui or args.rviz:
            input('Press Enter to quit.')
    finally:
        if markers is not None:
            markers._stop_publishing()
        world.exit()


if __name__ == '__main__':
    raise SystemExit(main())
